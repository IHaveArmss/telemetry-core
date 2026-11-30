#include <gtest/gtest.h>

// Minimal M0 smoke test proving that:
// 1. Bazel downloads and compiles @googletest//:gtest_main
// 2. C++20 + strict warnings (-Wall -Wextra -Wpedantic -Werror) succeed
// 3. AddressSanitizer (--config=asan) links and executes cleanly on this machine
//
// TEST(TestSuiteName, TestCaseName) registers a test automatically with
// GoogleTest; `@googletest//:gtest_main` supplies `int main()`.
TEST(SmokeTest, ToolchainReady) {
  EXPECT_EQ(1 + 1, 2);
}
