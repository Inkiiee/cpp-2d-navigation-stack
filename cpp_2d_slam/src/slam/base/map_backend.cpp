#include "map_backend.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>

namespace{
    // 모든 MapBackend가 나눠 쓰는 revision 발급기. swapMapData로 내용을 맞바꿔도
    // 이전에 본 값과 겹치지 않도록 인스턴스별이 아니라 전역으로 센다.
    std::atomic<std::uint64_t> g_next_revision{1};

    std::uint64_t nextRevision(){
        return g_next_revision.fetch_add(1, std::memory_order_relaxed);
    }

    // 셀 인덱스로 바꿀 좌표를 int 범위 안으로 자른다(아주 큰 반경 등에서 overflow 방지).
    int clampToCell(double value){
        constexpr double kLimit = static_cast<double>(INT_MAX / 4);
        return static_cast<int>(std::clamp(value, -kLimit, kLimit));
    }
}

namespace rcl_map_backend{
    MapBackend::MapBackend(double resolution): pos_r(resolution), revision_(nextRevision()) {}
    MapBackend::~MapBackend(){}

    weight_map_index_type MapBackend::get_map_index(double x, double y) const{
        int cell_x = static_cast<int>(std::ceil(x / pos_r));
        int cell_y = static_cast<int>(std::ceil(y / pos_r));
        return {cell_x, cell_y};
    }

    int MapBackend::tileCoord(int cell){
        // 음수 셀도 아래로 내림하는 정수 나눗셈.
        return cell >= 0 ? cell / kTileSize : -((-cell - 1) / kTileSize) - 1;
    }

    int MapBackend::cellIndex(int cell_x, int cell_y, const TileKey& tile){
        const int local_x = cell_x - tile.first * kTileSize;
        const int local_y = cell_y - tile.second * kTileSize;
        return local_y * kTileSize + local_x;
    }

    bool MapBackend::isEmptyCell(const Cell& cell){
        return cell.hit == 0 && cell.miss == 0;
    }

    MapBackend::Cell& MapBackend::touchCell(int gx, int gy){
        const TileKey key{tileCoord(gx), tileCoord(gy)};
        Tile& tile = tiles_[key];  // 없으면 빈 셀로 채운 타일을 만든다
        return tile.cells[static_cast<size_t>(cellIndex(gx, gy, key))];
    }

    void MapBackend::addHit(int gx, int gy){
        Cell& cell = touchCell(gx, gy);
        if(isEmptyCell(cell)){
            ++cell_count_;
        }
        if(cell.hit < kMaxHitCount) cell.hit += 1;
    }

    void MapBackend::markModified(){
        revision_ = nextRevision();
    }

    template<typename Fn>
    void MapBackend::forEachCell(Fn&& fn) const{
        std::vector<std::pair<TileKey, const Tile*>> sorted;
        sorted.reserve(tiles_.size());
        for(const auto& entry : tiles_){
            sorted.emplace_back(entry.first, &entry.second);
        }
        std::sort(sorted.begin(), sorted.end(), [](const auto& lhs, const auto& rhs){
            return lhs.first.second != rhs.first.second
                ? lhs.first.second < rhs.first.second
                : lhs.first.first < rhs.first.first;
        });
        for(const auto& [key, tile] : sorted){
            for(int local_y = 0; local_y < kTileSize; ++local_y){
                for(int local_x = 0; local_x < kTileSize; ++local_x){
                    const Cell& cell = tile->cells[static_cast<size_t>(local_y * kTileSize + local_x)];
                    if(isEmptyCell(cell)) continue;
                    fn(key.first * kTileSize + local_x, key.second * kTileSize + local_y, cell);
                }
            }
        }
    }

    template<typename Fn>
    void MapBackend::forEachCellInBox(int gx0, int gy0, int gx1, int gy1, Fn&& fn) const{
        if(gx0 > gx1 || gy0 > gy1){
            return;
        }
        const int tx0 = tileCoord(gx0), tx1 = tileCoord(gx1);
        const int ty0 = tileCoord(gy0), ty1 = tileCoord(gy1);
        const auto visit = [&](const TileKey& key, const Tile& tile){
            const int base_x = key.first * kTileSize;
            const int base_y = key.second * kTileSize;
            const int ly0 = std::max(gy0 - base_y, 0), ly1 = std::min(gy1 - base_y, kTileSize - 1);
            const int lx0 = std::max(gx0 - base_x, 0), lx1 = std::min(gx1 - base_x, kTileSize - 1);
            for(int local_y = ly0; local_y <= ly1; ++local_y){
                for(int local_x = lx0; local_x <= lx1; ++local_x){
                    const Cell& cell = tile.cells[static_cast<size_t>(local_y * kTileSize + local_x)];
                    if(isEmptyCell(cell)) continue;
                    fn(base_x + local_x, base_y + local_y, cell);
                }
            }
        };

        const long long range_tiles =
            static_cast<long long>(tx1 - tx0 + 1) * static_cast<long long>(ty1 - ty0 + 1);
        if(range_tiles <= static_cast<long long>(tiles_.size())){
            // 범위 안 타일 좌표를 차례로 조회한다(보통 반경 5 m면 7x7개).
            for(int ty = ty0; ty <= ty1; ++ty){
                for(int tx = tx0; tx <= tx1; ++tx){
                    const auto it = tiles_.find(TileKey{tx, ty});
                    if(it != tiles_.end()){
                        visit(it->first, it->second);
                    }
                }
            }
            return;
        }

        // 범위가 실제 타일 수보다 넓으면 있는 타일만 골라서 같은 순서로 돈다.
        std::vector<std::pair<TileKey, const Tile*>> sorted;
        for(const auto& entry : tiles_){
            const TileKey& key = entry.first;
            if(key.first >= tx0 && key.first <= tx1 && key.second >= ty0 && key.second <= ty1){
                sorted.emplace_back(key, &entry.second);
            }
        }
        std::sort(sorted.begin(), sorted.end(), [](const auto& lhs, const auto& rhs){
            return lhs.first.second != rhs.first.second
                ? lhs.first.second < rhs.first.second
                : lhs.first.first < rhs.first.first;
        });
        for(const auto& [key, tile] : sorted){
            visit(key, *tile);
        }
    }

    void MapBackend::addPos(const std::vector<double>& x, const std::vector<double>& y){
        for(size_t i=0; i<x.size(); i++){
            weight_map_index_type index = get_map_index(x[i], y[i]);
            Cell& cell = touchCell(index.first, index.second);
            if(isEmptyCell(cell)){
                cell.hit = 1;
                ++cell_count_;
            }
        }
        markModified();
    }

    void MapBackend::markFreeRay(weight_map_index_type origin, weight_map_index_type target, const std::unordered_set<weight_map_index_type, PairHash>& hit_cells){
        int x0 = origin.first;
        int y0 = origin.second;
        int x1 = target.first;
        int y1 = target.second;

        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        // ray 위의 셀은 대부분 같은 타일에 이어지므로 마지막 타일을 기억해 해시 조회를 줄인다.
        // unordered_map은 rehash해도 원소 주소가 그대로라 포인터를 들고 있어도 된다.
        TileKey cached_key{INT_MIN, INT_MIN};
        Tile* cached_tile = nullptr;

        while(x0 != x1 || y0 != y1){
            weight_map_index_type current = {x0, y0};
            if(current != origin && hit_cells.find(current) == hit_cells.end()){
                const TileKey key{tileCoord(x0), tileCoord(y0)};
                if(!cached_tile || key != cached_key){
                    const auto it = tiles_.find(key);
                    cached_tile = it == tiles_.end() ? nullptr : &it->second;
                    cached_key = key;
                }
                Cell* cell = cached_tile ? &cached_tile->cells[static_cast<size_t>(cellIndex(x0, y0, key))] : nullptr;
                if(cell && cell->hit >= kRayStopHitCount){
                    // 이미 장애물로 확인된 셀 → ray가 관통할 수 없음 → ray 중단
                    break;
                }
                if(!cell){
                    cached_tile = &tiles_[key];
                    cached_key = key;
                    cell = &cached_tile->cells[static_cast<size_t>(cellIndex(x0, y0, key))];
                }
                if(isEmptyCell(*cell)){
                    ++cell_count_;
                }
                if(cell->miss < kMaxMissCount) cell->miss += 1;
            }

            int err2 = 2 * err;
            if(err2 > -dy){
                err -= dy;
                x0 += sx;
            }
            if(err2 < dx){
                err += dx;
                y0 += sy;
            }
        }
    }

    void MapBackend::updateOccupancyMap(double sensor_x, double sensor_y, const std::vector<double>& x, const std::vector<double>& y){
        std::unordered_set<weight_map_index_type, PairHash> hit_cells;
        hit_cells.reserve(x.size());
        weight_map_index_type origin = get_map_index(sensor_x, sensor_y);

        for(size_t i=0; i<x.size(); i++){
            weight_map_index_type index = get_map_index(x[i], y[i]);
            hit_cells.insert(index);
        }

        // hit 기록 (상한 적용)
        for(const auto& index : hit_cells){
            addHit(index.first, index.second);
            markFreeRay(origin, index, hit_cells);
        }
        markModified();
    }

    bool MapBackend::isStaticCell(const Cell& cell){
        const int total = static_cast<int>(cell.hit) + static_cast<int>(cell.miss);
        if(total < kMinObservationCount) return false;  // 최소 관측 횟수를 넘긴 셀만

        double occupied_ratio = static_cast<double>(cell.hit) / total;
        return occupied_ratio >= kOccupiedRatioThreshold;
    }

    void MapBackend::getPos(std::vector<double>& x, std::vector<double>& y, bool static_only){
        x.clear();
        y.clear();
        x.reserve(cell_count_);
        y.reserve(cell_count_);

        forEachCell([&](int gx, int gy, const Cell& cell){
            if(static_only && !isStaticCell(cell)) return;
            x.push_back(gx * pos_r);
            y.push_back(gy * pos_r);
        });
    }

    void MapBackend::getAdjacentPos(const RobotBasePose& pose, std::vector<double>& x, std::vector<double>& y, double radius, bool static_only){
        getAdjacentPosDownsampled(pose, x, y, radius, 0.0, static_only);
    }

    void MapBackend::getAdjacentPosDownsampled(const RobotBasePose& pose, std::vector<double>& x, std::vector<double>& y, double radius, double downsample_res, bool static_only){
        x.clear();
        y.clear();
        if(!std::isfinite(pose.tx) || !std::isfinite(pose.ty) || std::isnan(radius)){
            return;
        }

        // downsample_res 해상도로 1포인트만 유지 (pos_r보다 coarse한 그리드). 0 이하면 다운샘플하지 않는다.
        const bool downsample = std::isfinite(downsample_res) && downsample_res > 0.0;
        const double inv_ds = downsample ? 1.0 / downsample_res : 0.0;
        std::unordered_set<weight_map_index_type, PairHash> seen;

        const double r2 = radius * radius;
        const auto collect = [&](int gx, int gy, const Cell& cell){
            if(static_only && !isStaticCell(cell)) return;

            const double cell_x = gx * pos_r;
            const double cell_y = gy * pos_r;
            const double dx = cell_x - pose.tx;
            const double dy = cell_y - pose.ty;
            if(dx * dx + dy * dy > r2) return;
            if(downsample){
                const int ds_x = static_cast<int>(std::floor(cell_x * inv_ds));
                const int ds_y = static_cast<int>(std::floor(cell_y * inv_ds));
                if(!seen.emplace(ds_x, ds_y).second) return;
            }
            x.push_back(cell_x);
            y.push_back(cell_y);
        };

        if(!std::isfinite(radius)){
            forEachCell(collect);
            return;
        }
        // 반경을 덮는 셀 범위의 타일만 본다. 맵 전체 크기와 무관하게 반경 크기에 비례한다.
        const double reach = std::abs(radius);
        const int gx0 = clampToCell(std::floor((pose.tx - reach) / pos_r));
        const int gx1 = clampToCell(std::ceil((pose.tx + reach) / pos_r));
        const int gy0 = clampToCell(std::floor((pose.ty - reach) / pos_r));
        const int gy1 = clampToCell(std::ceil((pose.ty + reach) / pos_r));
        forEachCellInBox(gx0, gy0, gx1, gy1, collect);
    }

    void MapBackend::clearMap(){
        tiles_.clear();
        cell_count_ = 0;
        markModified();
    }

    void MapBackend::swapMapData(MapBackend& other){
        tiles_.swap(other.tiles_);
        std::swap(cell_count_, other.cell_count_);
        std::swap(frame_index, other.frame_index);
        markModified();
        other.markModified();
    }

    void MapBackend::rebuildFromSubmaps(
        const std::vector<double>& sensor_xs, const std::vector<double>& sensor_ys,
        const std::vector<std::vector<double>>& point_xs, const std::vector<std::vector<double>>& point_ys)
    {
        tiles_.clear();
        cell_count_ = 0;
        markModified();
        size_t n = sensor_xs.size();
        if(n == 0) return;

        // 1) Bounding box 계산
        double bmin_x = sensor_xs[0], bmax_x = sensor_xs[0];
        double bmin_y = sensor_ys[0], bmax_y = sensor_ys[0];
        for(size_t s = 0; s < n; s++){
            bmin_x = std::min(bmin_x, sensor_xs[s]);
            bmax_x = std::max(bmax_x, sensor_xs[s]);
            bmin_y = std::min(bmin_y, sensor_ys[s]);
            bmax_y = std::max(bmax_y, sensor_ys[s]);
            for(size_t i = 0; i < point_xs[s].size(); i++){
                bmin_x = std::min(bmin_x, point_xs[s][i]);
                bmax_x = std::max(bmax_x, point_xs[s][i]);
                bmin_y = std::min(bmin_y, point_ys[s][i]);
                bmax_y = std::max(bmax_y, point_ys[s][i]);
            }
        }

        // Grid 범위 (get_map_index와 동일하게 std::ceil 사용)
        int gmin_x = static_cast<int>(std::floor(bmin_x / pos_r)) - 2;
        int gmin_y = static_cast<int>(std::floor(bmin_y / pos_r)) - 2;
        int gmax_x = static_cast<int>(std::ceil(bmax_x / pos_r)) + 2;
        int gmax_y = static_cast<int>(std::ceil(bmax_y / pos_r)) + 2;

        int W = gmax_x - gmin_x + 1;
        int H = gmax_y - gmin_y + 1;
        size_t grid_size = static_cast<size_t>(W) * H;

        // 2) Flat grid 할당 (타일 조회 대신 배열 → Bresenham O(1) 접근)
        std::vector<uint8_t> hit_grid(grid_size, 0);
        std::vector<uint8_t> miss_grid(grid_size, 0);
        std::vector<uint8_t> is_hit(grid_size, 0);  // 서브맵 단위 hit 마커

        // 상한과 ray 중단 기준은 증분 갱신(updateOccupancyMap)과 같은 클래스 상수를 쓴다.

        // 3) 서브맵별 처리
        std::vector<std::pair<int,int>> hit_cells;  // is_hit 클리어용 인덱스 저장

        for(size_t s = 0; s < n; s++){
            int ox = static_cast<int>(std::ceil(sensor_xs[s] / pos_r));
            int oy = static_cast<int>(std::ceil(sensor_ys[s] / pos_r));

            hit_cells.clear();

            // Hit 셀 마킹 (dedup)
            for(size_t i = 0; i < point_xs[s].size(); i++){
                int gx = static_cast<int>(std::ceil(point_xs[s][i] / pos_r));
                int gy = static_cast<int>(std::ceil(point_ys[s][i] / pos_r));
                int lx = gx - gmin_x, ly = gy - gmin_y;
                if(lx < 0 || lx >= W || ly < 0 || ly >= H) continue;
                size_t idx = static_cast<size_t>(ly) * W + lx;
                if(!is_hit[idx]){
                    is_hit[idx] = 1;
                    hit_cells.emplace_back(gx, gy);
                    if(hit_grid[idx] < kMaxHitCount) hit_grid[idx]++;
                }
            }

            // Bresenham ray tracing (센서 → hit 셀, free 셀에 miss 기록)
            for(const auto& [hx, hy] : hit_cells){
                int x0 = ox, y0 = oy;
                int dx = std::abs(hx - x0), dy = std::abs(hy - y0);
                int sx = (x0 < hx) ? 1 : -1, sy = (y0 < hy) ? 1 : -1;
                int err = dx - dy;

                while(x0 != hx || y0 != hy){
                    if(x0 != ox || y0 != oy){
                        int lx = x0 - gmin_x, ly = y0 - gmin_y;
                        if(lx >= 0 && lx < W && ly >= 0 && ly < H){
                            size_t ci = static_cast<size_t>(ly) * W + lx;
                            if(is_hit[ci]){
                                // hit 셀은 건너뜀
                            } else if(hit_grid[ci] >= kRayStopHitCount){
                                break;  // 이미 장애물 → ray 중단
                            } else {
                                if(miss_grid[ci] < kMaxMissCount) miss_grid[ci]++;
                            }
                        }
                    }
                    int err2 = 2 * err;
                    if(err2 > -dy){ err -= dy; x0 += sx; }
                    if(err2 < dx){ err += dx; y0 += sy; }
                }
            }

            // is_hit 클리어 (다음 서브맵을 위해)
            for(const auto& [gx, gy] : hit_cells){
                int lx = gx - gmin_x, ly = gy - gmin_y;
                is_hit[static_cast<size_t>(ly) * W + lx] = 0;
            }
        }

        // 4) Flat grid → 타일 변환 (1회만)
        for(int ly = 0; ly < H; ly++){
            for(int lx = 0; lx < W; lx++){
                size_t idx = static_cast<size_t>(ly) * W + lx;
                if(hit_grid[idx] > 0 || miss_grid[idx] > 0){
                    Cell& cell = touchCell(lx + gmin_x, ly + gmin_y);
                    cell.hit = hit_grid[idx];
                    cell.miss = miss_grid[idx];
                    ++cell_count_;
                }
            }
        }
    }

    void MapBackend::incrementFrameIndex(){
        frame_index++;
    }

    void MapBackend::getOccupancyGridData(std::vector<int8_t>& data, int& width, int& height,
                                          double& origin_x, double& origin_y) const
    {
        if(cell_count_ == 0){
            data.clear();
            width = height = 0;
            origin_x = origin_y = 0;
            return;
        }

        // 관측된 셀의 인덱스 범위 계산
        int min_gx = INT_MAX, max_gx = INT_MIN;
        int min_gy = INT_MAX, max_gy = INT_MIN;
        for(const auto& [key, tile] : tiles_){
            for(int local_y = 0; local_y < kTileSize; ++local_y){
                for(int local_x = 0; local_x < kTileSize; ++local_x){
                    if(isEmptyCell(tile.cells[static_cast<size_t>(local_y * kTileSize + local_x)])) continue;
                    const int gx = key.first * kTileSize + local_x;
                    const int gy = key.second * kTileSize + local_y;
                    min_gx = std::min(min_gx, gx);
                    max_gx = std::max(max_gx, gx);
                    min_gy = std::min(min_gy, gy);
                    max_gy = std::max(max_gy, gy);
                }
            }
        }

        width = max_gx - min_gx + 1;
        height = max_gy - min_gy + 1;
        origin_x = min_gx * pos_r;
        origin_y = min_gy * pos_r;

        data.assign(static_cast<size_t>(width) * height, -1);  // 관측이 없는 셀은 unknown(-1)

        for(const auto& [key, tile] : tiles_){
            for(int local_y = 0; local_y < kTileSize; ++local_y){
                for(int local_x = 0; local_x < kTileSize; ++local_x){
                    const Cell& cell = tile.cells[static_cast<size_t>(local_y * kTileSize + local_x)];
                    if(isEmptyCell(cell)) continue;
                    const int lx = key.first * kTileSize + local_x - min_gx;
                    const int ly = key.second * kTileSize + local_y - min_gy;
                    // 스캔 매칭 레퍼런스(static_only)와 동일한 기준으로 판정한다.
                    data[static_cast<size_t>(ly) * width + lx] = isStaticCell(cell) ? 100 : 0;
                }
            }
        }
    }
}
