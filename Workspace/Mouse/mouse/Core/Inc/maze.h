#ifndef INC_MAZE_H_
#define INC_MAZE_H_

#include <stdint.h>
#include <stdbool.h>

/* ================= KÍCH THƯỚC MÊ CUNG ================= */
#define MAZE_SIZE            16          // Chuẩn 16x16 (hoặc đổi thành 8, 4 khi test)
#define MAZE_GOAL_MIN        ((MAZE_SIZE / 2) - 1) // Ví dụ: 16x16 thì goal là 7 và 8
#define MAZE_GOAL_MAX        (MAZE_SIZE / 2)
#define DIST_INF             999U

/* ================= ĐỊNH NGHĨA HƯỚNG LA BÀN ================= */
typedef enum {
    DIR_NORTH = 0,   // Hướng Bắc (Y tăng)
    DIR_EAST  = 1,   // Hướng Đông (X tăng)
    DIR_SOUTH = 2,   // Hướng Nam  (Y giảm)
    DIR_WEST  = 3    // Hướng Tây  (X giảm)
} Direction_t;

/* ================= BITMASK BIỂU DIỄN TƯỜNG ================= */
#define WALL_NORTH           (1U << 0)
#define WALL_EAST            (1U << 1)
#define WALL_SOUTH           (1U << 2)
#define WALL_WEST            (1U << 3)
#define CELL_VISITED         (1U << 4)

/* ================= BIẾN TOÀN CỤC BẢN ĐỒ ================= */
extern uint8_t maze_walls[MAZE_SIZE][MAZE_SIZE];
extern uint16_t maze_dist[MAZE_SIZE][MAZE_SIZE];
extern uint8_t robot_x;
extern uint8_t robot_y;
extern Direction_t robot_dir;

/* ================= NGUYÊN MẪU HÀM ================= */
void Maze_Init(void);
void Maze_Update_Walls(void);
void Maze_Flood_Fill(uint8_t target_min_x, uint8_t target_min_y, uint8_t target_max_x, uint8_t target_max_y);
Direction_t Maze_Get_Best_Direction(void);
void Maze_Execute_Move(Direction_t next_dir);
bool Maze_Is_At_Goal(void);
void Maze_Explore_To_Goal(void);

#endif /* INC_MAZE_H_ */
