# Extracted group: planning
# From 'RUNMAXSPEED copy.PY'

def heading_to_side(world_heading_deg):
    h = int(world_heading_deg) % 360
    return SIDE_ORDER[(h // 90) % 4]

def mark_exit(cell, side):
    x, y = cell
    exits.add((x, y, side))

def manhattan(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def is_move_safe(ep_gimbal, rel_dir):
    world_heading = clamp_heading(heading + rel_dir)
    nx, ny = get_next_position(current_x, current_y, world_heading)
    if not in_bounds(nx, ny):
        return False
    if (nx, ny) in obstacle_map or is_wall_between((current_x, current_y), (nx, ny)):
        return False

    d1 = get_distance_for_relative_direction(ep_gimbal, rel_dir)
    d  = d1
    if abs(d1 - WALL_THRESHOLD) < RECHECK_BAND:
        d2 = measure_direction(ep_gimbal, rel_dir)
        d  = _robust_reduce([d1, d2])

    # ใช้ hysteresis ฝั่ง "เปิดทาง"
    return d > (WALL_THRESHOLD + WALL_MARGIN_CLOSE)

def scan_with_gimbal(ep_gimbal, force_scan=False):
    global current_x, current_y, visited, known_free, obstacle_map

    pos = (current_x, current_y)
    directions_data = {}

    if not force_scan and is_trusted_area(pos):
        data = create_directions_from_trusted(pos)
        print_cell_matrix(pos)
        try:
            approach_wall_to_band(ep_chassis, ep_gimbal)
        except Exception as e:
            print(f"⚠️ approach_wall_to_band error: {e}")
        return data

    print(f"📡 สแกน ToF @ {pos}")
    walkable_neighbors = set()
    order = [(0,"หน้า"), (270,"ซ้าย"), (90,"ขวา"), (180,"หลัง")]

    for rel, direction_name in order:
        world_heading = clamp_heading(heading + rel)
        nx, ny = get_next_position(current_x, current_y, world_heading)
        out_of_bounds = not in_bounds(nx, ny)

        # --- วัดระยะหนาแน่น + recheck ถ้าใกล้ threshold ---
        dist1 = get_distance_for_relative_direction(ep_gimbal, rel)

        cur_m = cell_details.get(pos) or [[0,0,0],[0,0,0],[0,0,0]]
        pr, pc = DIR_TO_MAT_IDX[int(rel)%360]
        prev_val = cur_m[pr][pc]  # 0/1/-1

        if abs(dist1 - WALL_THRESHOLD) < RECHECK_BAND:
            dist2 = measure_direction(ep_gimbal, rel)
            dist  = _robust_reduce([dist1, dist2])
        else:
            dist  = dist1

        # Mark exit if next cell is outside and distance appears very large
        try:
            if out_of_bounds and dist is not None and dist > EXIT_DIST_MM:
                side = heading_to_side(world_heading)
                mark_exit(pos, side)
        except Exception:
            pass

        # ===== Immediate proximity safety check (raw ToF) =====
        try:
            tof_val = tof_distances[0]
        except Exception:
            tof_val = None
        if tof_val is not None:
            try:
                v = int(tof_val)
            except Exception:
                v = None
            if v is not None and v < 200:
                delta_m = (200 - v) / 1000.0
                if direction_name == "หน้า":
                    ep_chassis.move(x=-delta_m, y=0, z=0, xy_speed=1).wait_for_completed()
                elif direction_name == "หลัง":
                    ep_chassis.move(x=delta_m, y=0, z=0, xy_speed=1).wait_for_completed()
                elif direction_name == "ขวา":
                    ep_chassis.move(x=0, y=-delta_m, z=0, xy_speed=1).wait_for_completed()
                elif direction_name == "ซ้าย":
                    ep_chassis.move(x=0, y=delta_m, z=0, xy_speed=1).wait_for_completed()

        can_walk = decide_walkable(prev_val, dist)

        update_cell_matrix_edge(pos, rel, can_walk, out_of_bounds=out_of_bounds)

        if can_walk and not out_of_bounds:
            known_free.add((nx, ny))
        else:
            # out of bounds or blocked -> treat as wall for planning
            add_wall_between(pos, (nx, ny))
            known_free.discard((nx, ny))

        if not out_of_bounds:
            update_extents(nx, ny)
        directions_data[rel] = {
            "name": direction_name,
            "world_heading": world_heading,
            "next_pos": (nx, ny),
            "distance": dist,
            "can_walk": can_walk,
            "visited": (nx, ny) in visited
        }

        print(f"  {direction_name}: dist≈{dist}mm, can_walk={can_walk}, next={nx,ny}")

    # คืนกิมบอลศูนย์ + หน่วง
    ep_gimbal.moveto(pitch=0, yaw=0,
                     pitch_speed=GIMBAL_PITCH_SPEED, yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
    time.sleep(GIMBAL_SETTLE_DELAY)

    # เก็บ neighbors ที่เดินได้ตาม directions_data (ป้องกันพลาด)
    for rel, v in directions_data.items():
        if v["can_walk"]:
            walkable_neighbors.add(v["next_pos"]) 

    # บันทึก trusted หลังรวบรวมเพื่อนบ้านที่เดินได้จริงแล้ว
    save_trusted_data(pos, walkable_neighbors)

    set_cell_center_state(pos, 1)

    print_cell_matrix(pos)


    # หลังสแกน หากมีผนังใด ๆ ในเซลล์ ปรับระยะให้อยู่ในช่วงที่เหมาะสม
    try:
        approach_wall_to_band(ep_chassis, ep_gimbal)
    except Exception as e:
        print(f"⚠️ approach_wall_to_band error: {e}")

    return directions_data

def create_directions_from_trusted(pos):
    """
    สร้างข้อมูลทิศทางจาก trusted_neighbors พร้อมกัน OOB (ออกนอกกรอบแมพ)
    - ไม่เพิ่ม frontier ถ้า cell ถัดไปอยู่นอกกรอบ
    - update_cell_matrix_edge ให้รู้ว่าเป็นขอบนอกแมพ (out_of_bounds=True)
    """
    global current_x, current_y, visited, heading

    directions_data = {}
    trusted_neighbors = get_trusted_neighbors(pos)
    # กรองให้เหลือเฉพาะพิกัดที่อยู่ในกรอบ (กันข้อมูลหลุดกรอบจาก trusted map)
    trusted_neighbors = {n for n in trusted_neighbors if in_bounds(*n)}

    set_cell_center_state(pos, 1)

    for rel, name in [(0, "หน้า"), (90, "ขวา"), (180, "หลัง"), (270, "ซ้าย")]:
        world_heading = clamp_heading(heading + rel)
        nx, ny = get_next_position(current_x, current_y, world_heading)

        # คำนวณสถานะออกนอกกรอบสำหรับ cell ถัดไป
        oob = not in_bounds(nx, ny)

        # เดินได้เฉพาะกรณี: อยู่ใน trusted_neighbors และไม่ออกนอกกรอบ
        can_walk = (nx, ny) in trusted_neighbors and not oob

        # อัปเดตขอบเมทริกซ์ (ให้รู้ว่าเป็นขอบนอกแมพถ้า oob=True)
        update_cell_matrix_edge(pos, rel, can_walk, out_of_bounds=oob)

        # จัดการ frontier - ไม่ใช้ frontier ใน DFS algorithm แล้ว

        directions_data[rel] = {
            "name": name,
            "world_heading": world_heading,
            "next_pos": (nx, ny),
            "distance": WALL_THRESHOLD + 100 if can_walk else WALL_THRESHOLD - 100,
            "can_walk": can_walk,
            "visited": (nx, ny) in visited,
            "trusted": True,
            "out_of_bounds": oob
        }

    return directions_data



def find_path_to(goal):
    start = (current_x, current_y)
    if start == goal: return [goal]
    open_set = [(0, start)]
    came = {}
    g = {start: 0}
    f = {start: manhattan(start, goal)}
    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur == goal:
            path = []
            while cur in came:
                path.append(cur)
                cur = came[cur]
            path.append(start)
            return list(reversed(path))
        for nb in get_neighbors(*cur):
            if not in_bounds(*nb):
                continue
            if is_wall_between(cur, nb): 
                continue
            if nb in obstacle_map:
                continue
            tg = g[cur] + 1
            if nb not in g or tg < g[nb]:
                came[nb] = cur
                g[nb] = tg
                f[nb] = tg + manhattan(nb, goal)
                heapq.heappush(open_set, (f[nb], nb))
    return None

def has_unvisited_options(pos):
    x, y = pos
    for n in get_neighbors(x, y):
        if not in_bounds(*n):
            continue
        if n not in visited and n not in obstacle_map and not is_wall_between(pos, n):
            return True
    return False

def find_nearest_position_with_unvisited_options(exclude_dead_ends=None):
    if exclude_dead_ends is None:
        exclude_dead_ends = set()
    start = (current_x, current_y)
    q = deque([start]); seen = {start}
    while q:
        p = q.popleft()
        if p in exclude_dead_ends:
            continue
        if has_unvisited_options(p): 
            return p
        for n in get_neighbors(*p):
            if not in_bounds(*n):
                continue
            if (n in known_free and n not in seen and 
                not is_wall_between(p, n) and n not in exclude_dead_ends):
                seen.add(n); q.append(n)
    return None

def follow_path(path, ep_chassis, ep_gimbal, trust_path=False):
    if not path or len(path) < 2:
        return
    for i in range(1, len(path)):
        target = path[i]
        dx = target[0] - current_x
        dy = target[1] - current_y
        if   dx == 1:  rel = 90
        elif dx == -1: rel = 270
        elif dy == 1:  rel = 0
        elif dy == -1: rel = 180
        else:
            continue

        if not in_bounds(*target):
            print("🛑 Target cell out of bounds; cancel path")
            break
        if not trust_path and not is_move_safe(ep_gimbal, rel):
            print("🛑 ToF unsafe; cancel path")
            break

        if   rel == 0:   move_forward(ep_chassis, ep_gimbal)
        elif rel == 90:  move_side(ep_chassis, ep_gimbal, left=False)
        elif rel == 270: move_side(ep_chassis, ep_gimbal, left=True)
        elif rel == 180: move_back(ep_chassis, ep_gimbal)

        set_cell_center_state((current_x, current_y), 1)
        visited.add((current_x, current_y))

        if not trust_path:
            if not is_trusted_area((current_x, current_y)):
                scan_with_gimbal(ep_gimbal, force_scan=True)
            else:
                _ = create_directions_from_trusted((current_x, current_y))
                print_cell_matrix((current_x, current_y))
                try:
                    approach_wall_to_band(ep_chassis, ep_gimbal)
                except Exception as e:
                    print(f"⚠️ approach_wall_to_band error: {e}")

def explore_around(ep_chassis, ep_gimbal):
    """สำรวจรอบ ๆ ตำแหน่งปัจจุบันแบบ stack-based ให้ครบทุกทาง"""
    global dead_ends
    print(f"🔍 เริ่ม Stack-based exploration จาก ({current_x}, {current_y})")
    exploration_stack = []

    while True:
        current_pos = (current_x, current_y)
        print(f"\n📍 ตำแหน่งปัจจุบัน: {current_pos}")

        dirs = scan_with_gimbal(ep_gimbal, force_scan=True)

        # รวบรวมทางใหม่
        candidates = []
        for rel, info in dirs.items():
            nxt = info["next_pos"]
            if info["can_walk"] and nxt is not None and nxt not in visited and nxt not in dead_ends:
                if not is_wall_between(current_pos, nxt):
                    dist0 = manhattan((0,0), nxt)
                    candidates.append((dist0, rel, nxt))

        candidates.sort(key=lambda x: x[0])

        if candidates:
            # ถ้ามีหลายทาง เก็บทางอื่นไว้ใน stack
            if len(candidates) > 1:
                for i in range(1, len(candidates)):
                    _, rel2, tgt2 = candidates[i]
                    exploration_stack.append((current_pos, rel2, tgt2))
                    print(f"  🔄 push stack: จาก {current_pos} ไป {tgt2} (dir {rel2}°)")
            # ไปทางสั้นสุดก่อน
            _, chosen_rel, chosen_pos = candidates[0]
            print(f"🚀 ไปทางสั้นสุด: {chosen_pos} (dir {chosen_rel}°)")
            if   chosen_rel == 0:   move_forward(ep_chassis, ep_gimbal)
            elif chosen_rel == 90:  move_side(ep_chassis, ep_gimbal, left=False)
            elif chosen_rel == 270: move_side(ep_chassis, ep_gimbal, left=True)
            elif chosen_rel == 180: move_back(ep_chassis, ep_gimbal)
            visited.add((current_x, current_y))
            set_cell_center_state((current_x, current_y), 1)
            time.sleep(0.02)
            continue

        # ไม่มีทางใหม่ -> ทางตัน
        print(f"🚫 ทางตันที่ {current_pos}")
        dead_ends.add(current_pos)

        # pop ทางแยกถอยกลับ
        if exploration_stack:
            jpos, rel_back, tgt = exploration_stack.pop()
            print(f"↩️ pop stack: กลับไป {jpos} แล้วไปทาง {rel_back}° -> {tgt}")
            if current_pos != jpos:
                path = find_path_to(jpos)
                if path and len(path) > 1:
                    follow_path(path, ep_chassis, ep_gimbal, trust_path=True)

            # re-scan ที่ junction แล้วลองไปทิศที่จดไว้
            dirs2 = scan_with_gimbal(ep_gimbal, force_scan=True)
            info2 = dirs2.get(rel_back)
            if info2 and info2["can_walk"] and tgt not in visited and tgt not in dead_ends:
                if   rel_back == 0:   move_forward(ep_chassis, ep_gimbal)
                elif rel_back == 90:  move_side(ep_chassis, ep_gimbal, left=False)
                elif rel_back == 270: move_side(ep_chassis, ep_gimbal, left=True)
                elif rel_back == 180: move_back(ep_chassis, ep_gimbal)
                visited.add((current_x, current_y))
                set_cell_center_state((current_x, current_y), 1)
                time.sleep(0.05)
                continue
            else:
                print("⚠️ ทางที่จดไว้ไปไม่ได้แล้ว ลองรอบถัดไป")
                continue

        # ไม่มีอะไรใน stack แล้ว
        print("✅ Stack ว่าง - รอบนี้ครบแล้ว")
        break

def explore_with_dfs(ep_chassis, ep_gimbal):
    global visited, known_free, obstacle_map, dead_ends

    visited.add((current_x, current_y))
    known_free.add((current_x, current_y))
    set_cell_center_state((current_x, current_y), 1)
    update_extents(current_x, current_y)

    print("=== 🚀 เริ่มต้นการสำรวจแบบ DFS Stack-based ===")
    print(f"📍 ตำแหน่งเริ่มต้น: ({current_x}, {current_y})")
    scan_with_gimbal(ep_gimbal, force_scan=True)

    steps = 0
    while True:
        steps += 1
        current_pos = (current_x, current_y)
        print(f"\n--- 🎯 Step {steps} @ {current_pos} ---")
        print(f"   Visited={len(visited)}, Free={len(known_free)}, Obst={len(obstacle_map)}, DeadEnds={len(dead_ends)}")

        # สำรวจแบบ DFS stack-based รอบจุดปัจจุบัน
        explore_around(ep_chassis, ep_gimbal)

        # หาตำแหน่งที่ยังมีทางเลือกใหม่ที่ยังไม่ได้สำรวจ
        print("🔍 มองหาตำแหน่งที่ยังมีทางใหม่")
        fb = find_nearest_position_with_unvisited_options(exclude_dead_ends=dead_ends)
        if fb and fb != current_pos:
            print(f"🔄 ไปยังตำแหน่งที่มีทางเลือก: {fb}")
            p = find_path_to(fb)
            if p:
                follow_path(p, ep_chassis, ep_gimbal, trust_path=True)
                continue
        
        print("✅ เสร็จสิ้น: ไม่มีทางเลือกเพิ่มเติมแล้ว")
        w, h = current_width_height()
        print(f"📊 ความคืบหน้า: {len(visited)} เซลล์, กรอบ {w}×{h}")
        break

    print("\n=== DFS exploration finished ===")
    return len(visited), steps

