#include "BenchmarkApp.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "particle-sim/Solver.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

#include "Scenes.h"

// Benchmark protocol, for every (particle count, thread count, run) selected in the panel:
//   fresh solver -> scene setup -> settle frames + warm-up frames (not measured) -> N measured frames.
// Every frame is one Update(1/60); only Update itself is timed, drawing and the UI are not.
// Several frames are simulated per rendered frame (within kStepBudgetMs) so a benchmark does not crawl at 60 FPS.

namespace
{
    using Clock = std::chrono::steady_clock;

    constexpr float  kFrameDt      = 1.0f / 60.0f;
    constexpr double kStepBudgetMs = 14.0;

    constexpr std::array<std::size_t, 4> kCounts  = { 1000, 4000, 16000, 64000 };
    constexpr std::array<std::size_t, 5> kThreads = { 1, 2, 4, 8, 0 }; // 0 = hardware concurrency

    // Layout (window 1600 x 900): settings top left, simulation top right, results along the bottom
    constexpr ImVec2 kSettingsPos  = { 10.0f, 10.0f };
    constexpr ImVec2 kSettingsSize = { 320.0f, 540.0f };
    constexpr ImVec2 kResultsPos   = { 10.0f, 560.0f };
    constexpr float  kViewLeft     = 340.0f;
    constexpr float  kViewBottom   = 550.0f;

    struct Settings
    {
        std::array<bool, kCounts.size()>  counts  = { true, true, true, false };
        std::array<bool, kThreads.size()> threads = { false, false, false, false, true };
        int  frames  = 200;
        int  warmup  = 60;
        int  runs    = 3;
        bool drawWhileMeasuring = true;
        int  liveCount = 4000;
    };

    struct Config
    {
        std::size_t count   = 0;
        std::size_t threads = 0;
        int         run     = 0;
    };

    struct Result
    {
        Config      config;
        std::size_t resolvedThreads = 0;

        double medianMs = 0.0;
        double p95Ms    = 0.0;
        double p99Ms    = 0.0;
        double maxMs    = 0.0;
        double meanSubsteps         = 0.0;
        double nsPerParticleSubstep = 0.0;

        // State after the last measured frame
        double densityRatio       = 0.0; // mean density / target density
        double kineticPerParticle = 0.0; // mean 0.5 * |v|^2 (mass 1)
        double meanNeighbours     = 0.0; // particles within the smoothing radius, self included
        std::size_t nonFinite     = 0;   // particles with a NaN or infinite position or velocity
    };

    double Percentile(std::vector<double> _values, double _p)
    {
        std::sort(_values.begin(), _values.end());
        std::size_t const index = static_cast<std::size_t>(std::ceil(_p * static_cast<double>(_values.size())));
        return _values[std::clamp<std::size_t>(index, 1, _values.size()) - 1];
    }

    void MeasureState(ParticleSim::Solver const& _solver, Result& _result)
    {
        std::vector<vec2> const& positions  = _solver.Positions();
        std::vector<vec2> const& velocities = _solver.Velocities();
        std::vector<float> const& densities = _solver.Densities();

        double density = 0.0, kinetic = 0.0, neighbours = 0.0;
        for (std::size_t i = 0; i < positions.size(); ++i)
        {
            vec2 const p = positions[i], v = velocities[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(v.x) || !std::isfinite(v.y))
            {
                ++_result.nonFinite;
                continue;
            }

            density += densities[i];
            kinetic += 0.5 * glm::dot(v, v);

            // The lookup was built from the predicted positions of the last substep: close enough to count
            std::size_t n = 0;
            _solver.ForEachInRadius(p, [&](uint32_t) { ++n; });
            neighbours += static_cast<double>(n);
        }

        double const finite = static_cast<double>(positions.size() - _result.nonFinite);
        if (finite == 0.0)
            return;
        _result.densityRatio       = density / finite / _solver.GetTargetDensity();
        _result.kineticPerParticle = kinetic / finite;
        _result.meanNeighbours     = neighbours / finite;
    }

    std::size_t ResolveThreads(std::size_t _threads)
    {
        return _threads != 0 ? _threads : std::max(1u, std::thread::hardware_concurrency());
    }

    std::string Timestamp()
    {
        std::time_t const now = std::time(nullptr);
        std::tm local{};
#ifdef _WIN32
        localtime_s(&local, &now);
#else
        localtime_r(&now, &local);
#endif
        char buffer[32];
        std::strftime(buffer, sizeof(buffer), "%Y%m%d-%H%M%S", &local);
        return buffer;
    }

    Color SpeedColor(vec2 _vel, float _maxSpeed)
    {
        float const t = glm::clamp(glm::length(_vel) / _maxSpeed, 0.0f, 1.0f);
        return {
            static_cast<unsigned char>(40 + 210 * t),
            static_cast<unsigned char>(90 + 100 * t),
            static_cast<unsigned char>(220 - 180 * t),
            255 };
    }

    class App
    {
    public:
        explicit App(Bench::Scene const& _scene) : m_scene(_scene) {}

        void Frame()
        {
            if (m_benchmarking)
                StepBenchmark();
            else
                StepLive();

            ImGuiLayer::BeginFrame();
            DrawSettings();
            DrawResults();

            if (m_solver && (!IsMeasuring() || m_settings.drawWhileMeasuring))
                DrawParticles();

            BeginDrawing();
            ClearBackground({ 30, 30, 30, 255 });
            Draw::Flush2D();
            if (m_solver && IsMeasuring() && !m_settings.drawWhileMeasuring)
                DrawText("Drawing paused while measuring", static_cast<int>(kViewLeft) + 20, 20, 20, GRAY);
            ImGuiLayer::EndFrame();
            EndDrawing();
        }

        void StartBenchmark()
        {
            m_queue.clear();
            for (std::size_t c = 0; c < kCounts.size(); ++c)
                for (std::size_t t = 0; t < kThreads.size(); ++t)
                    for (int run = 1; run <= m_settings.runs; ++run)
                        if (m_settings.counts[c] && m_settings.threads[t])
                            m_queue.push_back({ kCounts[c], kThreads[t], run });

            if (m_queue.empty())
            {
                m_status = "Select at least one particle count and one thread count";
                return;
            }

            m_results.clear();
            m_current = 0;
            m_csvPath = std::string(GetApplicationDirectory()) + "benchmark-" + std::string(m_scene.name) + "-" + Timestamp() + ".csv";
            m_status.clear();
            m_solver.reset();
            m_benchmarking = true;
        }

    private:
        bool IsMeasuring() const
        {
            return m_benchmarking && m_frame >= MeasureStart();
        }

        int MeasureStart() const
        {
            return m_scene.settleFrames + m_settings.warmup;
        }

        // Simulates one frame of the current scene; returns the time Update took
        double Step()
        {
            if (m_scene.perFrame)
                m_scene.perFrame(*m_solver, m_frame, static_cast<float>(m_frame) * kFrameDt);

            Clock::time_point const start = Clock::now();
            m_solver->Update(kFrameDt);
            double const ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();

            ++m_frame;
            return ms;
        }

        void Reset(std::size_t _count, std::size_t _threads)
        {
            m_solver = std::make_unique<ParticleSim::Solver>();
            m_solver->SetThreadCount(_threads);
            m_scene.setup(*m_solver, _count, 1);
            m_frame = 0;
        }

        // --- Benchmark -----------------------------------------------------------------------------------

        void StepBenchmark()
        {
            Clock::time_point const start = Clock::now();
            while (m_benchmarking && std::chrono::duration<double, std::milli>(Clock::now() - start).count() < kStepBudgetMs)
            {
                if (!m_solver)
                {
                    Config const& config = m_queue[m_current];
                    Reset(config.count, config.threads);
                    m_frameMs.clear();
                    m_substeps = 0;
                }

                bool const measuring = IsMeasuring();
                double const ms = Step();
                if (!measuring)
                    continue;

                m_frameMs.push_back(ms);
                m_substeps += m_solver->LastSubstepCount();
                if (static_cast<int>(m_frameMs.size()) >= m_settings.frames)
                    FinishConfig();
            }
        }

        void FinishConfig()
        {
            Config const& config = m_queue[m_current];

            Result r;
            r.config          = config;
            r.resolvedThreads = ResolveThreads(config.threads);
            r.medianMs = Percentile(m_frameMs, 0.50);
            r.p95Ms    = Percentile(m_frameMs, 0.95);
            r.p99Ms    = Percentile(m_frameMs, 0.99);
            r.maxMs    = *std::max_element(m_frameMs.begin(), m_frameMs.end());

            double totalMs = 0.0;
            for (double ms : m_frameMs)
                totalMs += ms;
            r.meanSubsteps         = static_cast<double>(m_substeps) / static_cast<double>(m_frameMs.size());
            r.nsPerParticleSubstep = totalMs * 1.0e6 / (static_cast<double>(m_substeps) * static_cast<double>(config.count));
            MeasureState(*m_solver, r);

            m_results.push_back(r);
            WriteCsv();

            m_solver.reset();
            if (++m_current >= m_queue.size())
            {
                m_benchmarking = false;
                m_status = "Done. Results saved to " + m_csvPath;
            }
        }

        // Rewritten after every run, so closing the window mid-benchmark keeps what finished
        void WriteCsv()
        {
            std::ofstream csv(m_csvPath);
            if (!csv)
            {
                m_status = "Cannot write " + m_csvPath;
                return;
            }

            csv << "scene,particles,threads,run,frames,median_ms,p95_ms,p99_ms,max_ms,mean_substeps,"
                   "ns_per_particle_substep,density_ratio,kinetic_per_particle,mean_neighbours,non_finite\n";
            for (Result const& r : m_results)
            {
                csv << m_scene.name << ',' << r.config.count << ',' << r.resolvedThreads << ',' << r.config.run << ',' << m_settings.frames << ','
                    << r.medianMs << ',' << r.p95Ms << ',' << r.p99Ms << ',' << r.maxMs << ','
                    << r.meanSubsteps << ',' << r.nsPerParticleSubstep << ','
                    << r.densityRatio << ',' << r.kineticPerParticle << ',' << r.meanNeighbours << ',' << r.nonFinite << '\n';
            }
        }

        // --- Live view -----------------------------------------------------------------------------------

        void StartLive()
        {
            std::size_t threads = 0;
            for (std::size_t t = 0; t < kThreads.size(); ++t)
            {
                if (m_settings.threads[t])
                {
                    threads = kThreads[t];
                    break;
                }
            }
            Reset(static_cast<std::size_t>(m_settings.liveCount), threads);
            m_lastStepMs = 0.0;
        }

        void StepLive()
        {
            if (!m_solver)
                StartLive();
            if (!m_paused)
                m_lastStepMs = Step();
        }

        // --- Drawing -------------------------------------------------------------------------------------

        void DrawParticles() const
        {
            ParticleSim::Bounds const& bounds = m_solver->GetBounds();
            vec2 const viewMin  = { kViewLeft, 20.0f };
            vec2 const viewMax  = { static_cast<float>(GetScreenWidth()) - 20.0f, kViewBottom };
            vec2 const viewSize = viewMax - viewMin;

            float const ppu = std::min(viewSize.x / bounds.Size().x, viewSize.y / bounds.Size().y);
            vec2 const viewCenter = (viewMin + viewMax) * 0.5f;
            auto toScreen = [&](vec2 _world) { return viewCenter + (_world - bounds.Center()) * ppu; };

            float const radius = std::max(1.0f, 0.25f * ppu);
            std::vector<vec2> const& positions  = m_solver->Positions();
            std::vector<vec2> const& velocities = m_solver->Velocities();
            for (std::size_t i = 0; i < positions.size(); ++i)
                Draw::Circle(toScreen(positions[i]), radius, SpeedColor(velocities[i], 30.0f));

            Draw::RecWF(viewCenter, bounds.Size() * ppu, DARKGRAY, 2.0f);
        }

        void DrawSettings()
        {
            ImGui::SetNextWindowPos(kSettingsPos, ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(kSettingsSize, ImGuiCond_FirstUseEver);
            ImGui::Begin("Benchmark");

            ImGui::Text("Scene: %.*s", static_cast<int>(m_scene.name.size()), m_scene.name.data());
            ImGui::TextWrapped("Stresses: %.*s", static_cast<int>(m_scene.stresses.size()), m_scene.stresses.data());
#ifndef NDEBUG
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "Debug build: timings are not representative");
#endif
            ImGui::Separator();

            ImGui::BeginDisabled(m_benchmarking);
            ImGui::TextUnformatted("Particles");
            for (std::size_t c = 0; c < kCounts.size(); ++c)
            {
                if (c > 0)
                    ImGui::SameLine();
                std::string const label = std::to_string(kCounts[c] / 1000) + "k";
                ImGui::Checkbox(label.c_str(), &m_settings.counts[c]);
            }

            ImGui::TextUnformatted("Threads");
            for (std::size_t t = 0; t < kThreads.size(); ++t)
            {
                if (t > 0)
                    ImGui::SameLine();
                std::string const label = kThreads[t] == 0 ? "All##threads" : std::to_string(kThreads[t]) + "##threads";
                ImGui::Checkbox(label.c_str(), &m_settings.threads[t]);
            }

            ImGui::DragInt("Measured frames", &m_settings.frames, 1.0f, 10, 5000);
            ImGui::DragInt("Warm-up frames", &m_settings.warmup, 1.0f, 0, 1000);
            ImGui::DragInt("Runs", &m_settings.runs, 0.1f, 1, 20);
            ImGui::EndDisabled();
            ImGui::Checkbox("Draw while measuring", &m_settings.drawWhileMeasuring);

            if (m_benchmarking)
            {
                if (ImGui::Button("Stop benchmark"))
                {
                    m_benchmarking = false;
                    m_solver.reset();
                    m_status = m_results.empty() ? "Stopped" : "Stopped. Finished runs saved to " + m_csvPath;
                }

                Config const& config = m_queue[m_current];
                int const measured = std::max(0, m_frame - MeasureStart());
                ImGui::Text("Run %zu / %zu: %zu particles, %zu threads, run %d",
                    m_current + 1, m_queue.size(), config.count, ResolveThreads(config.threads), config.run);
                ImGui::Text(m_frame < m_scene.settleFrames ? "Settling %d / %d"
                          : m_frame < MeasureStart()       ? "Warming up %d / %d"
                          :                                  "Measuring %d / %d",
                    m_frame < m_scene.settleFrames ? m_frame : m_frame < MeasureStart() ? m_frame - m_scene.settleFrames : measured,
                    m_frame < m_scene.settleFrames ? m_scene.settleFrames : m_frame < MeasureStart() ? m_settings.warmup : m_settings.frames);
                ImGui::ProgressBar(static_cast<float>(m_current) / static_cast<float>(m_queue.size()));
            }
            else if (ImGui::Button("Run benchmark"))
            {
                StartBenchmark();
            }

            if (!m_status.empty())
                ImGui::TextWrapped("%s", m_status.c_str());

            ImGui::Separator();
            ImGui::TextUnformatted("Live view (between benchmarks)");
            ImGui::BeginDisabled(m_benchmarking);
            ImGui::DragInt("Live particles", &m_settings.liveCount, 50.0f, 100, 100000);
            if (ImGui::Button("Restart"))
                StartLive();
            ImGui::SameLine();
            if (ImGui::Button(m_paused ? "Resume" : "Pause"))
                m_paused = !m_paused;
            if (!m_benchmarking && m_solver)
                ImGui::Text("Update %.2f ms, %d substeps, frame %d", m_lastStepMs, m_solver->LastSubstepCount(), m_frame);
            ImGui::EndDisabled();

            ImGui::End();
        }

        void DrawResults() const
        {
            ImGui::SetNextWindowPos(kResultsPos, ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(static_cast<float>(GetScreenWidth()) - 20.0f, static_cast<float>(GetScreenHeight()) - kResultsPos.y - 10.0f), ImGuiCond_FirstUseEver);
            ImGui::Begin("Results");

            constexpr char const* kHeaders[] = {
                "Particles", "Threads", "Run", "Median ms", "p95 ms", "p99 ms", "Max ms",
                "Substeps", "ns/particle/substep", "Density/target", "KE/particle", "Neighbours", "NaN" };

            ImGuiTableFlags const flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
            if (ImGui::BeginTable("results", static_cast<int>(std::size(kHeaders)), flags))
            {
                ImGui::TableSetupScrollFreeze(0, 1);
                for (char const* header : kHeaders)
                    ImGui::TableSetupColumn(header);
                ImGui::TableHeadersRow();

                for (Result const& r : m_results)
                {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn(); ImGui::Text("%zu", r.config.count);
                    ImGui::TableNextColumn(); ImGui::Text("%zu", r.resolvedThreads);
                    ImGui::TableNextColumn(); ImGui::Text("%d", r.config.run);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.medianMs);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.p95Ms);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.p99Ms);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.maxMs);
                    ImGui::TableNextColumn(); ImGui::Text("%.2f", r.meanSubsteps);
                    ImGui::TableNextColumn(); ImGui::Text("%.1f", r.nsPerParticleSubstep);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.densityRatio);
                    ImGui::TableNextColumn(); ImGui::Text("%.3f", r.kineticPerParticle);
                    ImGui::TableNextColumn(); ImGui::Text("%.1f", r.meanNeighbours);
                    ImGui::TableNextColumn();
                    if (r.nonFinite > 0)
                        ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "%zu", r.nonFinite);
                    else
                        ImGui::TextUnformatted("0");
                }
                ImGui::EndTable();
            }
            ImGui::End();
        }

        Bench::Scene const& m_scene;
        Settings m_settings;

        std::unique_ptr<ParticleSim::Solver> m_solver;
        int m_frame = 0;

        // Benchmark
        bool                m_benchmarking = false;
        std::vector<Config> m_queue;
        std::size_t         m_current = 0;
        std::vector<double> m_frameMs;
        long long           m_substeps = 0;
        std::vector<Result> m_results;
        std::string         m_csvPath;
        std::string         m_status;

        // Live view
        bool   m_paused     = false;
        double m_lastStepMs = 0.0;
    };
}

int Bench::RunApp(std::string_view _sceneName)
{
    Scene const* scene = FindScene(_sceneName);
    if (!scene)
        return 1;

    Window window({ 1600, 900 }, "Confluence Benchmark - " + std::string(scene->name));
    ImGuiLayer::Init();
    {
        App app(*scene);
        app.StartBenchmark(); // starts on launch: nothing to type or click
        while (!window.ShouldClose())
            app.Frame();
    }
    ImGuiLayer::Shutdown();
    return 0;
}
