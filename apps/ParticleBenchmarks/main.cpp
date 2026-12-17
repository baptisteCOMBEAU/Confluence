#include "BenchmarkApp.h"

// Each benchmark executable is this file built with its own BENCH_SCENE (see CMakeLists.txt)
int main()
{
    return Bench::RunApp(BENCH_SCENE);
}
