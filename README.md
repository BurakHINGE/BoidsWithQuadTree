# 🐦 Boids Simulation with Quadtree Spatial Indexing

![C](https://img.shields.io/badge/C-00599C?style=flat-square&logo=c&logoColor=white) ![Makefile](https://img.shields.io/badge/Build-Makefile-brightgreen?style=flat-square) ![raylib](https://img.shields.io/badge/raylib-5.5-black?style=flat-square) ![MIT License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

---

## 📌 Version Info
 ● Current Version: v1.0.0

---

## 📖 Overview

A real-time **Boids flocking simulation** in C11 (using **raylib 5.5**) that progresses from naive $O(N^2)$ neighbor search (Part I) and uniform spatial grid partitioning (Part II) to an adaptive **Quadtree** spatial index (Part III).  
Beyond implementing the tree from scratch with strict memory-leak verification, the project benchmarks **when** a Quadtree outperforms brute force or a uniform spatial grid, and **how** workload characteristics (flock size, spatial clustering, and query radius) govern data-structure selection.

---

## ✨ Implemented Modules & Tasks

### `src/quadtree.c` — Quadtree Data Structure
- **Lifecycle (Task 1):** `qtCreate`, `qtFree` (recursive post-order cleanup, leak-free).
- **Insertion & Adaptive Splitting (Task 2):** `split`, `qtInsert` with `LEAF_CAPACITY = 4` and `MAX_DEPTH = 10` guard against infinite recursion on coincident points.
- **Spatial Range Queries (Task 3):** `qtQuery` pruning subtrees whose bounding boxes do not intersect the search square.
- **Tree Metrics (Task 4):** `qtHeight`, `qtCountNodes`.
- **Incremental Removal & Merging (Task 6):** `qtFindLeaf`, `merge`, `qtRemove` collapsing sibling leaves back into their parent when total occupancy $\le 4$.
- **Nearest-Boid Search (Task 7):** `qtNearest` using `boxDistanceSq` branch-and-bound pruning and visiting the point-containing quadrant first.

### `src/boids.c` — Simulation Integration
- **Full Rebuild Mode (Task 5):** `buildTree`, `findNeighborsQuadtree` rebuilding the quadtree every frame.
- **Incremental Update Mode (Task 6):** `updateTree` using a **two-pass** strategy (Pass 1: remove boids that left their leaf; Pass 2: re-insert movers at new positions) to prevent coordinate mixing during leaf splits.

---

## 📊 Benchmark Results & Findings

Measured headless via `make bench` across 100 to 10,000 boids (frame time and tree upkeep in `ms/frame`):

| Boids ($N$) | Brute Force (ms/frame) | Quadtree Rebuild (ms/frame) | Incremental Update (ms/frame) | Quadtree Upkeep (ms/frame) | Update Upkeep (ms/frame) |
|---:|---:|---:|---:|---:|---:|
| 100 | 0.019 | 0.015 | 0.010 | 0.007 | 0.001 |
| 500 | 0.186 | 0.141 | 0.116 | 0.033 | 0.011 |
| 1,000 | 0.621 | 0.361 | 0.329 | 0.051 | 0.018 |
| 2,000 | 2.238 | 1.145 | 1.116 | 0.094 | 0.034 |
| 5,000 | 13.618 | 6.557 | 6.295 | 0.255 | 0.095 |
| 10,000 | 55.278 | 20.340 | 19.745 | 0.451 | 0.137 |

### Additional Experiments
- **Nearest-Boid Search (`./bench --method quadtree --n 10000 --nearest 5000`):** `0.62 ms` with Quadtree vs. `23.32 ms` with brute force (**37.61× faster**).
- **Degenerate Same-Point Spawn (`./bench --method quadtree --n 1000 --spawn same-point --frames 0`):** `height = 10` (`MAX_DEPTH`), `nodes = 41` ($1 + 4 \times 10$), demonstrating the same worst-case degeneration behavior as an unbalanced Binary Search Tree.

### Key Data-Structure Trade-Offs
1. **Crossover & Scaling:** Quadtree outperforms brute force even at 100 boids (`0.015 ms` vs. `0.019 ms`) and reaches **2.7×** overall frame speedup at 10,000 boids.
2. **Incremental Update Upkeep:** `updateTree` cuts tree upkeep cost by **63%–86%** (`0.451 ms` → `0.137 ms` at 10,000 boids) because only ~1%–1.7% of boids cross leaf boundaries per frame.
3. **Why Two Passes Are Required:** Removing and reinserting in a single pass mixes old and new coordinates during `split`, causing movers to be lost or mislocated during subsequent `qtRemove` calls.
4. **Grid vs. Quadtree:** A uniform spatial grid is preferable for evenly distributed boids with a fixed, known `NEIGHBOR_RADIUS` (checking at most 9 cells via array indexing), while a Quadtree excels on clustered distributions, large sparse worlds, or variable/unknown search radii (such as nearest-neighbor queries).

---

## 🛠️ Build & Run

```bash
# Build interactive simulation window (also compiles bundled raylib 5.5 on first run)
make
./boids          # Press M to switch neighbor method, T to toggle quadtree boxes

# Run unit & memory-leak tests (Tasks 1–7)
make test
./run_tests 3    # Run checks for a specific task

# Run headless benchmarks (Task 8)
make bench
./bench --method brute --n 1000
./bench --method quadtree --n 1000
./bench --method update --n 1000

# Extra memory checking with AddressSanitizer (Linux / macOS)
make asan
```

---

## 📂 Project Structure

```text
├── Makefile
├── README.md
├── raylib/          # Bundled raylib 5.5 source
├── src/
│   ├── boid.h       # Boid struct
│   ├── dynarray.h   # Dynamic array for leaf storage
│   ├── quadtree.h   # Quadtree interface
│   ├── quadtree.c   # Quadtree implementation (Tasks 1–4, 6, 7)
│   ├── boids.h      # Simulation interface
│   ├── boids.c      # Flocking & Quadtree integration (Tasks 5, 6)
│   ├── main.c       # Interactive raylib window
│   ├── bench.c      # Headless benchmark runner (Task 8)
│   └── timer.h      # High-resolution timing helpers
└── tests/           # Automated task & memory-leak test suite
```

---

## 📌 Version History

| Version | Date | Summary |
|---:|---|---|
| `v1.0.0` | 2026-12-11 | Initial public release with Quadtree implementation (Tasks 1–7), headless benchmarks (Task 8), and performance analysis |
