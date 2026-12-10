#include "hotdog/grid_map.hpp"

#include <algorithm>
#include <cmath>

namespace hotdog {

namespace {
constexpr float kMaxClear = 3.0f;   // 이보다 먼 거리는 구별하지 않는다 (m)
}

GridMap::GridMap(int nx, int ny, double res, double x0, double y0, const std::uint8_t* occ,
                 const std::uint8_t* high)
    : nx_(nx), ny_(ny), res_(res), x0_(x0), y0_(y0) {
  static_.assign(occ, occ + static_cast<std::size_t>(nx) * ny);
  if (high != nullptr) {
    high_.assign(high, high + static_cast<std::size_t>(nx) * ny);
  } else {
    high_ = static_;
  }
  rebuild();
}

bool GridMap::to_cell(Vec2 p, int& ix, int& iy) const {
  ix = static_cast<int>(std::floor((p.x - x0_) / res_));
  iy = static_cast<int>(std::floor((p.y - y0_) / res_));
  return inside(ix, iy);
}

double GridMap::clearance(Vec2 p) const {
  int ix, iy;
  return to_cell(p, ix, iy) ? clear_[index(ix, iy)] : 0.0;
}

int GridMap::add_keepout(Vec2 center, double radius) {
  discs_.push_back({next_id_, center, radius});
  rebuild();
  return next_id_++;
}

void GridMap::remove_keepout(int id) {
  auto it = std::remove_if(discs_.begin(), discs_.end(), [id](const Disc& d) { return d.id == id; });
  if (it != discs_.end()) {
    discs_.erase(it, discs_.end());
    rebuild();
  }
}

void GridMap::rebuild() {
  occ_ = static_;
  for (const Disc& d : discs_) {
    int cx, cy;
    to_cell(d.center, cx, cy);
    const int r = static_cast<int>(std::ceil(d.radius / res_)) + 1;
    for (int iy = std::max(cy - r, 0); iy <= std::min(cy + r, ny_ - 1); ++iy) {
      for (int ix = std::max(cx - r, 0); ix <= std::min(cx + r, nx_ - 1); ++ix) {
        if (dist(to_world(ix, iy), d.center) <= d.radius) occ_[index(ix, iy)] = 1;
      }
    }
  }
  // 막힌 칸까지의 거리: 두 번 훑는 챔퍼 거리 변환 (옆 칸 1, 대각선 칸 sqrt 2).
  const float big = kMaxClear / static_cast<float>(res_);
  const float diag = 1.41421356f;
  clear_.assign(occ_.size(), big);
  for (std::size_t i = 0; i < occ_.size(); ++i) {
    if (occ_[i]) clear_[i] = 0.0f;
  }
  auto relax = [this](int ix, int iy, int jx, int jy, float step) {
    if (!inside(jx, jy)) return;
    float& d = clear_[index(ix, iy)];
    d = std::min(d, clear_[index(jx, jy)] + step);
  };
  for (int iy = 0; iy < ny_; ++iy) {
    for (int ix = 0; ix < nx_; ++ix) {
      relax(ix, iy, ix - 1, iy, 1.0f);
      relax(ix, iy, ix, iy - 1, 1.0f);
      relax(ix, iy, ix - 1, iy - 1, diag);
      relax(ix, iy, ix + 1, iy - 1, diag);
    }
  }
  for (int iy = ny_ - 1; iy >= 0; --iy) {
    for (int ix = nx_ - 1; ix >= 0; --ix) {
      relax(ix, iy, ix + 1, iy, 1.0f);
      relax(ix, iy, ix, iy + 1, 1.0f);
      relax(ix, iy, ix + 1, iy + 1, diag);
      relax(ix, iy, ix - 1, iy + 1, diag);
    }
  }
  for (float& d : clear_) d *= static_cast<float>(res_);
}

bool GridMap::line_clear(Vec2 a, Vec2 b, double min_clearance) const {
  const double len = dist(a, b);
  const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * res_))));
  for (int k = 0; k <= n; ++k) {
    const Vec2 p = a + (b - a) * (static_cast<double>(k) / n);
    int ix, iy;
    if (!to_cell(p, ix, iy) || clear_[index(ix, iy)] < min_clearance) return false;
  }
  return true;
}

namespace {

// a 에서 b 까지 (끝의 skip_end 미터는 빼고) layer 에 막힌 칸이 없는가.
bool ray_free(const GridMap& map, const std::vector<std::uint8_t>& layer, Vec2 a, Vec2 b, double skip_end) {
  const double len = dist(a, b);
  if (len <= skip_end) return true;
  const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * map.res()))));
  for (int k = 0; k <= n; ++k) {
    const double s = len * k / n;
    if (s > len - skip_end) break;
    const Vec2 p = a + (b - a) * (s / len);
    int ix, iy;
    if (!map.to_cell(p, ix, iy)) return false;
    if (layer[map.index(ix, iy)]) return false;
  }
  return true;
}

}  // namespace

bool GridMap::sight(Vec2 a, Vec2 b, double skip_end) const { return ray_free(*this, high_, a, b, skip_end); }

bool GridMap::open(Vec2 a, Vec2 b, double skip_end) const { return ray_free(*this, static_, a, b, skip_end); }

}  // namespace hotdog
