#include <filesystem>
#include <string>

#include "catch2/catch.hpp"
#include "system/loggerd/route_clock.h"

static std::string bounds(const std::string &path) {
  char buf[64];
#ifdef __APPLE__
  auto size = getxattr(path.c_str(), "user.carrot.clock", buf, sizeof(buf), 0, 0);
#else
  auto size = getxattr(path.c_str(), "user.carrot.clock", buf, sizeof(buf));
#endif
  return size > 0 ? std::string(buf, size) : "";
}

TEST_CASE("late clock sync backfills completed and partial segments in one route only", "[route-records]") {
  char root[] = "/tmp/route-clock-XXXXXX";
  REQUIRE(mkdtemp(root) != nullptr);
  const auto first = std::string(root) + "/0", second = std::string(root) + "/1";
  std::filesystem::create_directory(first);
  std::filesystem::create_directory(second);
  const uint64_t sec = 1000000000ULL;
  RouteClock clock;
  clock.start(30 * sec, 1750000030 * sec);
  clock.sample(32 * sec, 1750000032 * sec, false);
  clock.close_segment(first, 90 * sec);
  CHECK(bounds(first).empty());
  clock.sample(93 * sec, 1750000093 * sec, false);
  clock.sample(94 * sec, 1760000094 * sec, true);
  CHECK(bounds(first) == "1760000030 1760000090");
  clock.close_segment(second, 110 * sec);
  CHECK(bounds(second) == "1760000090 1760000110");
  std::filesystem::remove_all(root);
}

TEST_CASE("a backwards correction before the first sample also fixes a short recording", "[route-records]") {
  char root[] = "/tmp/clock-step-XXXXXX";
  REQUIRE(mkdtemp(root) != nullptr);
  const uint64_t sec = 1000000000ULL;
  RouteClock clock;
  clock.start(20 * sec, 1760007220 * sec);
  clock.sample(19 * sec, 1760007219 * sec, true);
  clock.sample(21 * sec, 1760000021 * sec, true);
  clock.close_segment(root, 34 * sec);
  CHECK(bounds(root) == "1760000020 1760000034");
  std::filesystem::remove(root);
}

TEST_CASE("an offline route without a fix and an already synchronized route keep mtimes", "[route-records]") {
  char root[] = "/tmp/clock-fallback-XXXXXX";
  REQUIRE(mkdtemp(root) != nullptr);
  const uint64_t sec = 1000000000ULL;
  for (bool valid : {false, true}) {
    RouteClock clock;
    clock.start(20 * sec, 1760000020 * sec);
    clock.sample(21 * sec, 1760000021 * sec, valid);
    clock.close_segment(root, 35 * sec);
    CHECK(bounds(root).empty());
  }
  std::filesystem::remove(root);
}

TEST_CASE("a second clock step waits for a fresh fix and ignores stale samples", "[route-records]") {
  char root[] = "/tmp/route-resync-XXXXXX";
  REQUIRE(mkdtemp(root) != nullptr);
  const uint64_t sec = 1000000000ULL;
  RouteClock clock;
  clock.start(20 * sec, 1760000020 * sec);
  clock.sample(21 * sec, 1760000021 * sec, true);
  clock.sample(30 * sec, 1750000030 * sec, false);
  clock.sample(25 * sec, 1760000025 * sec, true);
  clock.close_segment(root, 40 * sec);
  CHECK(bounds(root).empty());
  clock.sample(41 * sec, 1770000041 * sec, true);
  CHECK(bounds(root) == "1770000020 1770000040");
  clock.sample(42 * sec, 1780000042 * sec, true);
  CHECK(bounds(root) == "1770000020 1770000040");
  std::filesystem::remove(root);
}
