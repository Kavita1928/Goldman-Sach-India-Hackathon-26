# Goldman Sachs India Hackathon '26 – Finalist Solutions

I was a Finalist in the Goldman Sachs India Hackathon '26.

This repository contains my solutions to the three competitive programming problems from the hackathon. The solutions are implemented with a focus on correctness, efficiency, and clear explanation of the underlying approach.

---

## Problem 1: Multi-Agent Drone Routing in a Temporal Urban Grid

Route a fleet of drones to complete deliveries on time while navigating dynamic No-Fly Zones (NFZs), limited battery, and charging station capacity.

### Approach

Written in Node.js. Each drone is modelled as a mutable state object (`x`, `y`, `t`, `battery`, `payload`, `path`).

**NFZ Collision Detection (`segBlocked`)**:
- For circular NFZs: uses the quadratic formula on the parametric ray to find the enter/exit fractions `f_enter`, `f_exit`. Converts fractions to timestamps and checks against the NFZ's `[T_start, T_end)` window.
- For rectangular NFZs: samples the segment at `ceil(distance)` steps and calls `ptInNFZ` at each point.

**Path Building (`buildLegs`)**:
- Recursively resolves a segment into a list of waypoints.
- On collision, tries **detour waypoints** first (`getDetourWPs`): for circles, tangent points and 12 evenly-spaced perimeter candidates (radius + margin); for rectangles, 8 corner/edge candidates.
- If no detour works after depth 2, falls back to **waiting** (`waitForClear`) — the drone holds position until all blocking NFZs deactivate on that path.

**Batch Assignment (greedy)**:
- Deliveries are globally sorted by deadline (earliest first).
- Each iteration picks the drone with the earliest available time.
- Packages are greedily added to a batch if: weight fits `max_payload`, deadline remains feasible (`deadlineFeasible`), and estimated energy fits within battery (`estimateEnergySimple`).
- Within a batch, packages are sorted **heaviest first** to minimize total energy (heavier items are dropped earlier, reducing payload weight on later legs).

**Energy & Charging**:
- Per-leg energy: `distance × (1 + current_payload_weight)`, with a 5% safety margin (`ENERGY_SAFETY = 1.05`).
- Before each delivery segment, remaining trip energy is re-estimated (`estimateEnergy` with actual detour distances); if battery is insufficient, `doCharge` routes to the nearest station and charges the exact deficit.
- On returning to warehouse, battery is reset to 500.

**Output**: Each drone's path is serialized to the flight manifest with coordinates rounded to 2 decimal places and proper action types (`PICKUP`, `DELIVER`, `CHARGE`, `CHARGE_COMPLETE`, `WAIT`, `WAYPOINT`, `RETURN`).

### Key Design Decisions

| Decision | Detail |
|----------|--------|
| NFZ check (circle) | Analytic ray–circle intersection; exact, no sampling error |
| NFZ check (rect) | Discrete sampling along segment; step count = `ceil(distance)` |
| Detour candidates | 2 tangent points + 12 perimeter points for circles; 8 corner/edge points for rectangles |
| Wait fallback | Iterates over all NFZ `T_end` values as candidates before brute-force search |
| Batch order | Heaviest-first delivery sequence to reduce energy on later (lighter) legs |
| Charging | Charge only the exact needed amount — avoids unnecessary wait time |

### Technology Selection: Node.js

- **Reasoning**: The problem's I/O is JSON, which Node.js handles natively. Floating-point geometry and the greedy scheduling loop are straightforward to express in JavaScript, and the platform provides `jsoncpp`-equivalent parsing for free via `JSON.parse`.

### Limitations & Improvements

1. **Rectangle NFZ Sampling**:
   - **Current Fix**: Discrete step sampling may miss very thin NFZ crossings if the step size is too large.
   - **Future Fix**: Implement a proper Liang–Barsky line-clipping algorithm for exact segment–rectangle intersection.
2. **Greedy Batch Assignment**:
   - **Current Fix**: Earliest-deadline-first greedy assignment works well for independent deliveries but does not globally minimize makespan.
   - **Future Fix**: Use a TSP-style solver or Hungarian algorithm for optimal multi-drone assignment.
3. **Charging Station Slot Contention**:
   - **Current Fix**: Slot count is read from input but not enforced (defaults to 99); drones charge without queuing.
   - **Future Fix**: Track a per-station occupancy timeline and implement a queue for drones waiting on a full station.

---

## Problem 2: Group Trip Planner

Build a scheduling engine for a multi-day group trip that plans and re-plans dynamically as real-world events occur.

### Approach

Parsed into a clean `Input` struct (users, activities, events). The solver maintains mutable state — `curUsers` (with `active`, `energy`, `budget`) and `weatherBlocked` (a `map<int, set<string>>`) — that is mutated by each event before replanning.

**`planDay` (bitmask brute-force)**:
- With at most 20 eligible activities, all `2ⁿ` non-empty subsets are enumerated via bitmask iteration.
- For each mask, totals for cost, energy, and duration are accumulated with **early exit** on infeasibility.
- Constraint bottlenecks: `minBudget = min(active user budgets)`, `minEnergy = min(active user energies)`.
- Satisfaction score: for each activity in the subset, count active users whose `tags` contain the activity's tag.
- **Tie-breaking** is a three-level comparison: `(-sat, cost, sorted ID list)` — the lexicographically smallest tuple wins.

**Initial plan**: Activities are planned greedily day by day. A global `used` set accumulates chosen activity IDs to enforce the no-repeat rule across days.

**Event processing** (in order):
- `WEATHER`: Inserts the tag into `weatherBlocked[day]`.
- `DROP`: Sets `user.active = false`.
- `FATIGUE`: Updates `user.energy`.
- `BUDGET`: Updates `user.budget`.

After each mutation, days `[eventDay .. D]` are fully replanned from scratch, re-using the `used` set rebuilt from days `[1 .. eventDay-1]`.

### Key Design Decisions

| Decision | Detail |
|----------|--------|
| Bitmask enumeration | `A ≤ 20` keeps max iterations at ~1M; early exit makes it fast in practice |
| Tie-breaking | Three-level tuple comparison with lexicographic ID list as final tiebreaker |
| Replanning | Full replan from event day; pre-event days are frozen and their activity IDs re-seeded into `used` |
| Constraints | Both budget and energy are bottlenecked by the most restricted **active** user |

### Technology Selection: C++

- **Reasoning**: Bit manipulation for subset enumeration is idiomatic and fast in C++. The `std::map<int, Activity>` provides stable ordered iteration over activity IDs, which is important for deterministic output.

### Limitations & Improvements

1. **Energy/Budget State Across Days**:
   - **Current Fix**: User state is updated globally when an event fires; replanning uses the new state for all affected days.
   - **Future Fix**: Model per-day snapshots of user state to correctly handle multiple events that affect the same user on different days.
2. **Constraint Check Ordering**:
   - **Current Fix**: Early exit breaks the inner loop as soon as any constraint is violated, but does not prune entire subtrees.
   - **Future Fix**: Use branch-and-bound with sorted activities to prune infeasible subtrees earlier.
---

## Problem 3: JSON → TypeScript Type Generator

Given a JSON array of objects, output a deterministic TypeScript `.d.ts` type declaration matching the expected output character-for-character.

### Approach

A custom recursive-descent JSON parser is written from scratch (no library) to produce a typed `JValue` tree with kinds: `null`, `boolean`, `number`, `string`, `array`, `object`.

The core logic runs in a `Solver` struct:

- **`visitObject2`**: Walks every object in the input array, tracking per-path record counts and per-key presence via `keySeen` and `pathRecordCount`. A field is marked `optional` if it is absent from any record, or first appears after the first record.
- **`addValue` / `addArrayElem`**: Accumulates type flags (`hasNull`, `hasBool`, `hasNumber`, `hasString`, `hasArray`, `hasObject`) and array element types per `FieldInfo`. For nested objects and array-of-objects, recursion is triggered on the child path.
- **`assignNames` (DFS)**:  Assigns interface names depth-first in alphabetical key order. The root name is reserved first. Each child name is derived as `key[0].toUpperCase() + key.slice(1)`. Collisions are resolved with numeric suffixes (`Address`, `Address2`, …) using a global `usedNames` set.
- **`typeString` / `computeArrayType`**: Builds the final TypeScript type string. Union components are collected into a `set<string>` and sorted by ASCII order. Multi-element array unions are wrapped in `(…)[]`.
- **`emit`**: Collects all `(name, path)` pairs from `pathToName`, sorts by name (ASCII), and emits each interface with properties sorted by ASCII key order.

### Key Design Decisions

| Decision | Detail |
|----------|--------|
| Path ID | Dot-joined key path (e.g., `.user.profile`) uniquely identifies each nested interface |
| Optionality | Tracked by comparing `keySeen[path][key]` against `pathRecordCount[path]` |
| Collision order | DFS alphabetical traversal — first encountered gets base name, next gets suffix `2` |
| Union sort | Standard `std::set<string>` provides ASCII sort automatically |
| Empty array | No element types seen → `unknown[]` |

### Technology Selection: C++

- **Reasoning**: The problem demands strict character-for-character output matching. C++ gives precise control over string ordering, `std::set` for automatic ASCII-sorted unions, and deterministic `std::map` iteration — all without any runtime surprises.

### Limitations & Improvements

1. **Unicode Escape Handling**:
   - **Current Fix**: `\uXXXX` sequences skip 4 characters without decoding, which is safe for the given constraints.
   - **Future Fix**: Implement full UTF-16 surrogate-pair decoding for complete JSON spec compliance.
2. **Optionality Detection**:
   - **Current Fix**: Two-pass tracking via `keySeen` and `pathRecordCount` handles most cases correctly.
   - **Future Fix**: A dedicated first-pass to collect all keys per path before merging would simplify the logic and eliminate edge cases in interleaved records.
---
---

