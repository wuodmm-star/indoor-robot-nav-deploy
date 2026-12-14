/*********************************************************************
 * FW-mid local change (2026-10-16), not part of upstream STVL 2.3.4:
 * motion-aware voxel decay.
 *
 *  1) Robot motion: while the robot drives forward, voxels that are already behind it
 *     (farther than behind_margin behind the robot centre and outside keep_radius)
 *     expire after behind_dist / speed seconds (clamped to [min_decay, voxel_decay]).
 *     Voxels ahead of / beside / near the robot keep the normal voxel_decay, so low
 *     obstacles in the lidar blind zone are still remembered until the robot passes them.
 *  2) Obstacle motion: fresh marks are clustered on a 2D grid and tracked. A small
 *     cluster (<= max_extent) that keeps moving in one direction (net displacement
 *     >= max(min_disp, 1.2 x its size), speed in [min_obst_speed, max_obst_speed],
 *     straightness >= straightness) is a moving obstacle. Once it has moved clear_away
 *     away from where it was, the voxels it left there (same 2D cells, marked within
 *     +-window of that moment and not re-marked since) are cleared - but only cells that
 *     became occupied when the obstacle got there (a cell that was already occupied before,
 *     e.g. a box the person brushed past, is left alone).
 * Both are off by default (upstream behaviour). Pure C++ so it can be unit tested.
 *********************************************************************/
#ifndef SPATIO_TEMPORAL_VOXEL_LAYER__MOTION_DECAY_HPP_
#define SPATIO_TEMPORAL_VOXEL_LAYER__MOTION_DECAY_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <utility>
#include <vector>

namespace volume_grid
{

struct MotionDecayParams
{
  // 1) robot motion
  bool robot_enabled = false;
  double keep_radius = 1.0;     // m, voxels this close to the robot centre are never shortened
  double behind_margin = 0.5;   // m, voxel must be this far behind the robot centre
  double behind_dist = 0.6;     // m, behind-voxel lifetime = behind_dist / forward speed
  double min_decay = 1.0;       // s
  double min_speed = 0.03;      // m/s, forward speed needed to apply rule 1
  // 2) obstacle motion
  bool obstacle_enabled = false;
  double cell = 0.1;            // m, 2D grid for clustering / trail cells
  double max_extent = 0.8;      // m, larger clusters (walls ...) are never tracked as moving
  int min_cells = 3;
  double min_disp = 0.6;        // m
  double min_obst_speed = 0.15;  // m/s
  double max_obst_speed = 2.5;   // m/s
  double straightness = 0.7;    // net displacement / path length
  double clear_away = 0.5;      // m, clear a trail cell once the obstacle is this far from it
  double clear_delay = 0.4;     // s, and at least this long after it was there
  double window = 0.35;         // s, voxel mark time must be within +-window of that moment
  double robot_exclude = 0.6;   // m, clusters closer than this to the robot are ignored
  double track_timeout = 0.6;   // s
  double history = 3.0;         // s
  double motion_window = 1.5;   // s, window used to decide "moving"
  double min_span = 0.6;        // s, a track must be at least this long to count as moving
  double streak_gap = 0.5;      // s, a cell unseen this long starts a new occupancy streak
  double arrive_slack = 0.3;    // s, cell occupied earlier than (track arrival - slack) = not its trail
};

struct RobotState
{
  bool valid = false;
  double x = 0.0, y = 0.0;      // robot position in the grid (global) frame
  double ux = 1.0, uy = 0.0;    // heading unit vector
  double v_fwd = 0.0;           // forward speed (body x), m/s
};

// Lifetime cap (s) for a voxel at (wx, wy) from rule 1, or a negative value for "no cap".
double RobotDecayCap(
  const MotionDecayParams & p, const RobotState & r, double wx, double wy, double voxel_decay);

using CellKey = int64_t;
CellKey MakeCellKey(double x, double y, double cell);

struct TrailWindow
{
  double t_lo, t_hi;
};
using TrailClears = std::unordered_map<CellKey, std::vector<TrailWindow>>;

class MovingObstacleTracker
{
public:
  struct TrackInfo
  {
    int id;
    double x, y, vx, vy, extent;
    bool moving;
  };

  explicit MovingObstacleTracker(const MotionDecayParams & p = MotionDecayParams())
  : p_(p) {}
  void SetParams(const MotionDecayParams & p) {p_ = p;}

  // Call after each marking pass: t = mark time, fresh = (x, y) of the points marked in this pass.
  void Update(
    double t, const std::vector<std::pair<float, float>> & fresh, double robot_x, double robot_y);
  // Trail cells to clear (cell -> mark-time windows); the internal list is emptied.
  TrailClears TakeClears();
  std::vector<TrackInfo> Tracks() const;
  size_t emitted_cells() const {return emitted_;}

private:
  struct Sample
  {
    double t, cx, cy, extent;
    int count;
    std::vector<CellKey> cells;
    std::vector<double> since;    // occupancy streak start of each cell at this moment
    bool emitted = false;
  };
  struct Track
  {
    int id;
    std::deque<Sample> hist;
    bool moving = false;
  };
  bool IsMoving(const Track & tr) const;
  void Velocity(const Track & tr, double & vx, double & vy) const;

  MotionDecayParams p_;
  std::vector<Track> tracks_;
  int next_id_ = 0;
  TrailClears clears_;
  std::unordered_map<CellKey, std::pair<double, double>> streak_;   // cell -> (first, last) seen
  size_t emitted_ = 0;
};

}  // namespace volume_grid

#endif  // SPATIO_TEMPORAL_VOXEL_LAYER__MOTION_DECAY_HPP_
