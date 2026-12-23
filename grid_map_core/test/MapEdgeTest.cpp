/*
 * MapEdgeTest.cpp
 *
 * Tests for shapes that overhang a map edge, on maps with positions on the resolution grid. Maps that follow a vehicle
 * have such positions, so a map edge is often at exactly 0.0. All results are compared with a scan of the whole map.
 */

#include "grid_map_core/GridMap.hpp"
#include "grid_map_core/GridMapMath.hpp"
#include "grid_map_core/Polygon.hpp"
#include "grid_map_core/iterators/CircleIterator.hpp"
#include "grid_map_core/iterators/EllipseIterator.hpp"
#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "grid_map_core/iterators/PolygonIterator.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#if defined(__SSE2__)
#include <xmmintrin.h>
#endif

using namespace grid_map;

namespace
{
using Cells = std::vector<std::pair<int, int>>;

// Libraries that are built with -ffast-math set this processor mode for the whole process. The bounding code must give
// the same result in both modes.
class ScopedFlushToZero
{
 public:
  explicit ScopedFlushToZero(const bool _enable) : previous_(read())
  {
    // Set both modes explicitly, because a loaded library can already have changed the mode.
    write(_enable ? (previous_ | kMask) : (previous_ & ~kMask));
  }
  ~ScopedFlushToZero() { write(previous_); }
  ScopedFlushToZero(const ScopedFlushToZero&) = delete;
  ScopedFlushToZero& operator=(const ScopedFlushToZero&) = delete;

 private:
#if defined(__SSE2__)
  static constexpr uint64_t kMask = 0x8040;  // flush to zero, denormals are zero
  static uint64_t read() { return _mm_getcsr(); }
  static void write(const uint64_t _value) { _mm_setcsr(static_cast<unsigned int>(_value)); }
#elif defined(__aarch64__)
  static constexpr uint64_t kMask = uint64_t(1) << 24;  // FPCR.FZ
  static uint64_t read()
  {
    uint64_t value;
    __asm__ volatile("mrs %0, fpcr" : "=r"(value));
    return value;
  }
  static void write(const uint64_t _value) { __asm__ volatile("msr fpcr, %0" : : "r"(_value)); }
#else
  static constexpr uint64_t kMask = 0;
  static uint64_t read() { return 0; }
  static void write(const uint64_t) {}
#endif
  const uint64_t previous_;
};

GridMap makeMap(const Length& _length, const double _resolution, const Position& _position, const bool _moved)
{
  GridMap map({"layer"});
  const Position start = _moved ? Position(_position - Position(7.0 * _resolution, -5.0 * _resolution)) : _position;
  map.setGeometry(_length, _resolution, start);
  if (_moved) map.move(_position);
  return map;
}

Cells scanMap(const GridMap& _map, const std::function<bool(const Position&)>& _is_inside)
{
  Cells cells;
  for (GridMapIterator it(_map); !it.isPastEnd(); ++it)
  {
    Position position;
    _map.getPosition(*it, position);
    if (_is_inside(position)) cells.emplace_back((*it)(0), (*it)(1));
  }
  std::sort(cells.begin(), cells.end());
  return cells;
}

// Stops if the iterator visits more cells than the map has.
template <typename T>
Cells visitedCells(const GridMap& _map, T _it)
{
  Cells cells;
  const size_t limit = static_cast<size_t>(_map.getSize().prod()) + 1u;
  for (; !_it.isPastEnd() && cells.size() < limit; ++_it)
  {
    EXPECT_TRUE(checkIfIndexInRange(*_it, _map.getSize()));
    cells.emplace_back((*_it)(0), (*_it)(1));
  }
  std::sort(cells.begin(), cells.end());
  return cells;
}

void expectIteratorsMatchScan(const GridMap& _map, const Position& _center, const double _radius)
{
  SCOPED_TRACE(::testing::Message() << "map: " << _map.getPosition().transpose() << " start index: "
                                    << _map.getStartIndex().transpose() << " center: " << _center.transpose()
                                    << " radius: " << _radius);
  // The center is not on a cell border, so no cell is exactly on the border of a shape.
  const Cells in_circle =
      scanMap(_map, [&](const Position& _p) { return (_p - _center).squaredNorm() <= _radius * _radius; });
  EXPECT_EQ(in_circle, visitedCells(_map, CircleIterator(_map, _center, _radius)));
  EXPECT_EQ(in_circle, visitedCells(_map, EllipseIterator(_map, _center, Length(2.0 * _radius, 2.0 * _radius))));

  Polygon polygon;
  for (int i = 0; i < 5; ++i)
  {
    const double angle = 0.3 + 2.0 * M_PI * i / 5.0;
    polygon.addVertex(_center + _radius * Position(std::cos(angle), std::sin(angle)));
  }
  EXPECT_EQ(scanMap(_map, [&](const Position& _p) { return polygon.isInside(_p); }),
            visitedCells(_map, PolygonIterator(_map, polygon)));
}
}  // namespace

TEST(MapEdge, BoundedPositionIsInsideAndAtTheCorrectEdge)
{
  for (const bool flush_to_zero : {false, true})
  {
    const ScopedFlushToZero mode(flush_to_zero);
    for (const double length : {0.5, 3.0, 11.0, 30.0, 1000.0})
    {
      const double half = 0.5 * length;
      // The first two positions put the lower or the upper edge at 0.0. The last two are typical UTM coordinates.
      for (const double map_position : {half, -half, 0.0, 0.1, half + 0.5, -half - 0.5, 465123.5, 5427891.0})
      {
        for (const double outside : {0.0, 1.0e-300, 1.0e-12, 0.3, 1.0e6, std::numeric_limits<double>::infinity()})
        {
          SCOPED_TRACE(::testing::Message() << "length: " << length << " map position: " << map_position << " outside: "
                                            << outside << " flush to zero: " << flush_to_zero);
          const Length map_length(length, length);
          const Position center(map_position, map_position);
          Position position(map_position - half - outside, map_position + half + outside);
          boundPositionToRange(position, map_length, center);

          EXPECT_TRUE(checkIfPositionWithinMap(position, map_length, center));
          const double tolerance = 1.0e-12 * std::max(length, std::fabs(map_position));
          EXPECT_NEAR(position.x(), map_position - half, tolerance);
          EXPECT_NEAR(position.y(), map_position + half, tolerance);
        }
      }
    }
  }
}

TEST(MapEdge, PositionInsideTheMapIsNotChanged)
{
  const Length length(30.0, 30.0);
  const Position center(15.0, -15.0);
  for (const double offset : {-14.999999, -3.7, 0.0, 14.999999})
  {
    const Position expected = center + Position(offset, -offset);
    Position position = expected;
    boundPositionToRange(position, length, center);
    EXPECT_EQ(expected.x(), position.x());
    EXPECT_EQ(expected.y(), position.y());
  }
}

TEST(MapEdge, BoundingEndsForMapsWithoutExtentAndForNan)
{
  for (const double map_position : {0.0, 15.0})
  {
    Position position(1.0, -1.0);
    boundPositionToRange(position, Length(0.0, 0.0), Position(map_position, map_position));
    EXPECT_TRUE(position.allFinite());

    Position position_nan(std::numeric_limits<double>::quiet_NaN(), 1.0);
    boundPositionToRange(position_nan, Length(30.0, 30.0), Position(map_position, map_position));
    SUCCEED();
  }
}

// The map moves in steps of one cell, as it does when it follows a vehicle. Each edge is at 0.0 at some step.
TEST(MapEdge, IteratorsMatchScanWhileMapEdgesCrossZero)
{
  const Length length(11.0, 8.0);
  const double resolution = 0.5;
  for (const bool flush_to_zero : {false, true})
  {
    const ScopedFlushToZero mode(flush_to_zero);
    for (const bool moved : {false, true})
    {
      for (int step = -14; step <= 14; ++step)
      {
        const Position map_position(step * resolution, 4.0 - step * resolution);
        const GridMap map = makeMap(length, resolution, map_position, moved);
        ASSERT_TRUE((map.getPosition() - map_position).isZero());
        for (const Position& offset : {Position(0.13, 0.07), Position(-3.13, 2.07), Position(4.13, -3.07)})
        {
          for (const double radius : {1.23, 4.56, 20.1}) expectIteratorsMatchScan(map, map_position + offset, radius);
        }
        if (HasFailure()) return;
      }
    }
  }
}

TEST(MapEdge, IteratorsMatchScanForOtherResolutions)
{
  for (const double resolution : {0.1, 0.25, 0.3, 1.0})
  {
    const double half = 20.0 * resolution;
    for (const double x : {half, -half, half + resolution})
    {
      for (const double y : {half, -half})
      {
        const GridMap map = makeMap(Length(2.0 * half, 2.0 * half), resolution, Position(x, y), true);
        expectIteratorsMatchScan(map, Position(x + 0.137 * resolution, y - 0.271 * resolution), 1.1 * half);
        expectIteratorsMatchScan(map, Position(x - 0.837 * half, y + 0.771 * half), 0.613 * half);
      }
    }
  }
}

TEST(MapEdge, ShapesOutsideTheMapStayEmpty)
{
  for (const bool moved : {false, true})
  {
    const GridMap map = makeMap(Length(30.0, 30.0), 0.5, Position(15.0, 15.0), moved);
    // The first center is close to the edge at 0.0, but the circle does not reach a cell center.
    for (const Position& center : {Position(-2.0, 15.0), Position(-50.0, -50.0), Position(15.0, 80.0)})
    {
      EXPECT_TRUE(CircleIterator(map, center, 2.1).isPastEnd());
      EXPECT_TRUE(EllipseIterator(map, center, Length(4.2, 4.2)).isPastEnd());
      Polygon polygon;
      polygon.addVertex(center + Position(2.1, 2.1));
      polygon.addVertex(center + Position(2.1, -2.1));
      polygon.addVertex(center + Position(-2.1, -2.1));
      polygon.addVertex(center + Position(-2.1, 2.1));
      EXPECT_TRUE(PolygonIterator(map, polygon).isPastEnd());
    }
  }
}

TEST(MapEdge, SubmapOverhangingAnEdgeAtZeroHasTheCorrectData)
{
  for (const bool moved : {false, true})
  {
    GridMap map = makeMap(Length(30.0, 30.0), 0.5, Position(15.0, 15.0), moved);
    for (GridMapIterator it(map); !it.isPastEnd(); ++it)
    {
      Position position;
      map.getPosition(*it, position);
      map.at("layer", *it) = static_cast<float>(position.x() + 100.0 * position.y());
    }

    bool success = false;
    const GridMap submap = map.getSubmap(Position(1.0, 1.0), Length(6.0, 6.0), success);
    ASSERT_TRUE(success);
    EXPECT_EQ(8, submap.getSize()(0));  // from 0.0 to 4.0
    EXPECT_EQ(8, submap.getSize()(1));
    for (GridMapIterator it(submap); !it.isPastEnd(); ++it)
    {
      Position position;
      submap.getPosition(*it, position);
      EXPECT_NEAR(position.x() + 100.0 * position.y(), submap.at("layer", *it), 1.0e-3);
    }
  }
}
