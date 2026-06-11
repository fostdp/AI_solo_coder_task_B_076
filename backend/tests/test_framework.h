#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace test {

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

static std::vector<TestCase>& registry() {
    static std::vector<TestCase> cases;
    return cases;
}

static int& passed_count() { static int c = 0; return c; }
static int& failed_count() { static int c = 0; return c; }
static int& current_assertions() { static int c = 0; return c; }

struct Register {
    Register(const char* name, std::function<void()> fn) {
        registry().push_back({name, fn});
    }
};

#define TEST_CASE(name) \
    static test::Register _reg_##name(#name, name); \
    static void name()

#define ASSERT_TRUE(expr) do { \
    test::current_assertions()++; \
    if (!(expr)) { \
        std::printf("  FAIL: %s (line %d): %s\n", __FILE__, __LINE__, #expr); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_FALSE(expr) ASSERT_TRUE(!(expr))

#define ASSERT_EQ(a, b) do { \
    test::current_assertions()++; \
    if ((a) != (b)) { \
        std::printf("  FAIL: %s (line %d): %s != %s\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_NE(a, b) do { \
    test::current_assertions()++; \
    if ((a) == (b)) { \
        std::printf("  FAIL: %s (line %d): %s == %s\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_LT(a, b) do { \
    test::current_assertions()++; \
    if (!((a) < (b))) { \
        std::printf("  FAIL: %s (line %d): !(%s < %s)\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_LE(a, b) do { \
    test::current_assertions()++; \
    if (!((a) <= (b))) { \
        std::printf("  FAIL: %s (line %d): !(%s <= %s)\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_GT(a, b) do { \
    test::current_assertions()++; \
    if (!((a) > (b))) { \
        std::printf("  FAIL: %s (line %d): !(%s > %s)\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_GE(a, b) do { \
    test::current_assertions()++; \
    if (!((a) >= (b))) { \
        std::printf("  FAIL: %s (line %d): !(%s >= %s)\n", __FILE__, __LINE__, #a, #b); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

#define ASSERT_NEAR(a, b, tol) do { \
    test::current_assertions()++; \
    double _da = static_cast<double>(a); \
    double _db = static_cast<double>(b); \
    if (std::abs(_da - _db) > static_cast<double>(tol)) { \
        std::printf("  FAIL: %s (line %d): |%s - %s| > %s (got %f vs %f, diff=%e)\n", \
            __FILE__, __LINE__, #a, #b, #tol, _da, _db, std::abs(_da - _db)); \
        throw std::runtime_error("assertion failed"); \
    } \
} while(0)

static int run_all() {
    int passed = 0, failed = 0;
    std::printf("\n========================================\n");
    std::printf("  Running %zu test cases\n", registry().size());
    std::printf("========================================\n\n");

    for (auto& tc : registry()) {
        current_assertions() = 0;
        std::printf("[ RUN  ] %s\n", tc.name.c_str());
        auto t0 = std::chrono::high_resolution_clock::now();
        try {
            tc.fn();
            auto t1 = std::chrono::high_resolution_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            std::printf("[ PASS ] %s (%d assertions, %.1f ms)\n",
                tc.name.c_str(), current_assertions(), ms);
            passed++;
        } catch (...) {
            auto t1 = std::chrono::high_resolution_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            std::printf("[ FAIL ] %s (%.1f ms)\n", tc.name.c_str(), ms);
            failed++;
        }
    }

    std::printf("\n========================================\n");
    std::printf("  Results: %d passed, %d failed\n", passed, failed);
    std::printf("========================================\n");
    return failed > 0 ? 1 : 0;
}

}
