// What one body should wear, independent of which skins have finished loading.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "thing.hpp"

namespace kcds::runtime::appearance::things {

// Leave space for the body's garments and the skins being readied beside them.
inline constexpr std::size_t kMostThingsPerBody = 64;

struct Selection {
  std::vector<std::shared_ptr<const Thing>> things;
  std::int64_t bags = 0;
  double bags_changed_at = 0.0;

  // Each frame brings the latest field. A remote bag change can wait, even when a pending
  // skin or a change of clothes makes the body update again before then.
  bool update(const std::vector<std::shared_ptr<const Thing>>& wanted, std::int64_t field,
              double now, bool remote) {
    constexpr double kBagSeconds = 0.5;
    const auto end = wanted.begin() + std::min(wanted.size(), kMostThingsPerBody);
    const bool changed = !std::equal(things.begin(), things.end(), wanted.begin(), end);
    if (changed) {
      things.assign(wanted.begin(), end);
    } else if (bags == field || (remote && now - bags_changed_at < kBagSeconds)) {
      return false;
    }
    bags = field;
    bags_changed_at = now;
    return true;
  }
};

}  // namespace kcds::runtime::appearance::things
