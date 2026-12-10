// Minimal zero-dependency test harness for the hm11 test suite.
#ifndef HM11_TEST_HARNESS_HPP
#define HM11_TEST_HARNESS_HPP

#include <cstdio>
#include <string>
#include <vector>
#include <functional>

namespace hm11test {

struct Registry {
  struct Case { std::string name; std::function<void()> fn; };
  std::vector<Case> cases;
  static Registry& instance() { static Registry r; return r; }
};

struct Registrar {
  Registrar(std::string name, std::function<void()> fn) {
    Registry::instance().cases.push_back({std::move(name), std::move(fn)});
  }
};

inline int& failures() { static int f = 0; return f; }
inline int& checks() { static int c = 0; return c; }

inline int run_all() {
  int failed_cases = 0;
  for (auto& c : Registry::instance().cases) {
    const int before = failures();
    c.fn();
    if (failures() != before) {
      ++failed_cases;
      std::fprintf(stderr, "[FAIL] %s\n", c.name.c_str());
    } else {
      std::fprintf(stderr, "[pass] %s\n", c.name.c_str());
    }
  }
  std::fprintf(stderr, "%d checks, %d failures in %d case(s)\n", checks(),
               failures(), failed_cases);
  return failed_cases == 0 ? 0 : 1;
}

}  // namespace hm11test

#define HMT_TEST(name)                                                     \
  static void test_##name();                                               \
  static ::hm11test::Registrar registrar_##name(#name, test_##name);       \
  static void test_##name()

#define HMT_CHECK(cond)                                                     \
  do {                                                                      \
    ++::hm11test::checks();                                                 \
    if (!(cond)) {                                                          \
      ++::hm11test::failures();                                             \
      std::fprintf(stderr, "  check failed at %s:%d: %s\n", __FILE__,       \
                   __LINE__, #cond);                                        \
    }                                                                       \
  } while (0)

#define HMT_CHECK_EQ(a, b) HMT_CHECK((a) == (b))

#define HMT_MAIN()                              \
  int main() { return ::hm11test::run_all(); }

#endif  // HM11_TEST_HARNESS_HPP
