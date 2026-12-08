#ifndef TEST_HARNESS_H_INCLUDED
#define TEST_HARNESS_H_INCLUDED

#include <cstdio>

namespace test
{
    inline int g_failures = 0;

    inline void Run(char const* _name, void (*_test)())
    {
        int const before = g_failures;
        _test();
        std::printf("[%s] %s\n", g_failures == before ? " OK " : "FAIL", _name);
    }

    inline int Finish()
    {
        std::printf("\n%d failure(s)\n", g_failures);
        return g_failures == 0 ? 0 : 1;
    }
}

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); ++test::g_failures; } } while (false)

#endif // !TEST_HARNESS_H_INCLUDED
