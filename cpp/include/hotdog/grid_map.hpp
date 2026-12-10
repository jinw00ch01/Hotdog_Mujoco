// 한 층의 2차원 점유 격자.
//
// 두 겹의 고정 지도를 가진다.
//   occ  : 로봇 몸 높이에 걸치는 것 (벽, 가구). 지나갈 수 없는 칸.
//   high : 허리 높이 위까지 올라오는 것 (벽, 장). 시야와 물줄기를 가리는 칸.
// 여기에 임무 중에 찾은 불과 사람 둘레의 접근 금지 원(keep-out)을 더한다.
// clearance(칸) 는 가장 가까운 막힌 칸까지의 거리 (m) 로, 로봇 반지름만큼 떨어진 칸만 지나간다.
#pragma once

#include <cstdint>
#include <vector>

#include "hotdog/types.hpp"

namespace hotdog {

class HOTDOG_API GridMap {
 public:
  GridMap() = default;
  GridMap(int nx, int ny, double res, double x0, double y0, const std::uint8_t* occ,
          const std::uint8_t* high = nullptr);

  bool valid() const { return nx_ > 0 && ny_ > 0; }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  double res() const { return res_; }
  int size() const { return nx_ * ny_; }
  int index(int ix, int iy) const { return iy * nx_ + ix; }
  bool inside(int ix, int iy) const { return ix >= 0 && iy >= 0 && ix < nx_ && iy < ny_; }

  bool to_cell(Vec2 p, int& ix, int& iy) const;
  Vec2 to_world(int ix, int iy) const { return {x0_ + (ix + 0.5) * res_, y0_ + (iy + 0.5) * res_}; }
  Vec2 to_world(int idx) const { return to_world(idx % nx_, idx / nx_); }

  bool occupied(int idx) const { return occ_[idx] != 0; }
  double clearance(int idx) const { return clear_[idx]; }
  double clearance(Vec2 p) const;                       // 지도 밖이면 0
  bool traversable(int idx, double radius) const { return clear_[idx] >= radius; }

  // 접근 금지 원. 돌려받은 번호로 지운다.
  int add_keepout(Vec2 center, double radius);
  void remove_keepout(int id);
  int keepout_count() const { return static_cast<int>(discs_.size()); }

  // a 에서 b 까지의 선분 위 모든 칸이 min_clearance 이상 떨어져 있는가.
  bool line_clear(Vec2 a, Vec2 b, double min_clearance) const;
  // a 에서 b 가 보이는가 (높은 장애물만 가린다. 끝점에서 skip_end 미터는 보지 않는다).
  bool sight(Vec2 a, Vec2 b, double skip_end = 0.0) const;
  // a 와 b 사이에 낮은 가구도 없는가 (접근 금지 원은 따지지 않는다). 낮은 카메라가 바닥의 불을 온전히 보려면 필요하다.
  bool open(Vec2 a, Vec2 b, double skip_end = 0.0) const;

 private:
  void rebuild();

  struct Disc {
    int id;
    Vec2 center;
    double radius;
  };

  int nx_ = 0, ny_ = 0;
  double res_ = 0.1, x0_ = 0.0, y0_ = 0.0;
  std::vector<std::uint8_t> static_, high_, occ_;
  std::vector<float> clear_;
  std::vector<Disc> discs_;
  int next_id_ = 1;
};

}  // namespace hotdog
