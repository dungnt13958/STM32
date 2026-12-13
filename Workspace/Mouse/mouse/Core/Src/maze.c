/**
 * @file    maze.c
 * @brief   Flood Fill BFS va may trang thai tham hiem me cung Micromouse.
 *
 * Quy uoc:
 *   - maze_walls[x][y], maze_dist[x][y]
 *   - DIR_NORTH = 0, DIR_EAST = 1, DIR_SOUTH = 2, DIR_WEST = 3
 *   - x tang ve phia Dong, y tang ve phia Bac
 *   - adc_l/adc_r/adc_fl/adc_fr la ADC tho; can hieu chuan nguong theo phan cung.
 */

#include "maze.h"
#include "motion.h"
#include "ir_sensor.h"
#include "system_ui.h"
#include "motor.h"

#include <stdbool.h>
#include <stdint.h>

uint8_t maze_walls[MAZE_SIZE][MAZE_SIZE];
uint16_t maze_dist[MAZE_SIZE][MAZE_SIZE];

uint8_t robot_x = 0U;
uint8_t robot_y = 0U;
Direction_t robot_dir = DIR_NORTH;

/* Queue BFS: moi o duoc dua vao queue toi da mot lan trong mot lan Flood Fill. */
static uint8_t queue_x[MAZE_SIZE * MAZE_SIZE];
static uint8_t queue_y[MAZE_SIZE * MAZE_SIZE];
static uint16_t q_head = 0U;
static uint16_t q_tail = 0U;

/* Thu tu huong: Bac, Dong, Nam, Tay. */
static const int8_t dx[4] = { 0,  1,  0, -1 };
static const int8_t dy[4] = { 1,  0, -1,  0 };
static const uint8_t wall_bit_dir[4] = {
    WALL_NORTH,
    WALL_EAST,
    WALL_SOUTH,
    WALL_WEST
};

static bool Maze_Is_Inside(int16_t x, int16_t y)
{
    return (x >= 0 && x < (int16_t)MAZE_SIZE &&
            y >= 0 && y < (int16_t)MAZE_SIZE);
}

static uint8_t Maze_Opposite_Direction(uint8_t dir)
{
    return (uint8_t)((dir + 2U) % 4U);
}

/**
 * @brief Ghi mot buc tuong vao ca hai o chia se canh do.
 *        Neu canh nam tren bien ngoai, chi ghi o hien tai.
 */
static void Maze_Set_Wall(uint8_t x, uint8_t y, Direction_t direction)
{
    uint8_t dir = (uint8_t)direction;
    int16_t nx;
    int16_t ny;

    if (x >= MAZE_SIZE || y >= MAZE_SIZE || dir >= 4U)
        return;

    maze_walls[x][y] |= wall_bit_dir[dir];

    nx = (int16_t)x + dx[dir];
    ny = (int16_t)y + dy[dir];

    if (Maze_Is_Inside(nx, ny))
    {
        uint8_t opposite = Maze_Opposite_Direction(dir);
        maze_walls[(uint8_t)nx][(uint8_t)ny] |= wall_bit_dir[opposite];
    }
}

/** @brief Khoi tao ban do, tuong bien va vi tri xuat phat. */
void Maze_Init(void)
{
    uint8_t x;
    uint8_t y;

    for (x = 0U; x < MAZE_SIZE; x++)
    {
        for (y = 0U; y < MAZE_SIZE; y++)
        {
            maze_walls[x][y] = 0U;
            maze_dist[x][y] = DIST_INF;

            if (y == (MAZE_SIZE - 1U)) maze_walls[x][y] |= WALL_NORTH;
            if (x == (MAZE_SIZE - 1U)) maze_walls[x][y] |= WALL_EAST;
            if (y == 0U)               maze_walls[x][y] |= WALL_SOUTH;
            if (x == 0U)               maze_walls[x][y] |= WALL_WEST;
        }
    }

    /* O xuat phat (0,0): tuong sau lung (Nam), ben trai (Tay) va ben phai (Dong). */
    maze_walls[0][0] |= (WALL_WEST | WALL_SOUTH | WALL_EAST);

    /* Dong bo canh phia Dong cua o (0,0) voi canh phia Tay cua o (1,0). */
    if (MAZE_SIZE > 1U)
        maze_walls[1][0] |= WALL_WEST;

    robot_x = 0U;
    robot_y = 0U;
    robot_dir = DIR_NORTH;

    q_head = 0U;
    q_tail = 0U;
}

/**
 * @brief Doc trang thai IR hien tai va cap nhat cac tuong tuyet doi vao ban do.
 * @note  IR_Update() thuong duoc goi dinh ky boi motion.c; ham nay doc mau moi nhat.
 */
void Maze_Update_Walls(void) {
    maze_walls[robot_x][robot_y] |= CELL_VISITED;

    // Dùng trực tiếp cờ đã nhận diện hoặc so sánh ADC thô:
    bool wall_front = sensor.SeeFrontWall; // hoặc (sensor.adc_fl > 800 || sensor.adc_fr > 800)
    bool wall_left  = sensor.SeeLeftWall;  // hoặc (sensor.adc_l > 600)
    bool wall_right = sensor.SeeRightWall; // hoặc (sensor.adc_r > 600)

    Direction_t dir_front = robot_dir;
    Direction_t dir_right = (robot_dir + 1) % 4;
    Direction_t dir_left  = (robot_dir + 3) % 4;

    if (wall_front) {
        maze_walls[robot_x][robot_y] |= (1U << dir_front);
        int8_t nx = robot_x + dx[dir_front];
        int8_t ny = robot_y + dy[dir_front];
        if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
            maze_walls[nx][ny] |= (1U << ((dir_front + 2) % 4));
        }
    }
    if (wall_right) {
        maze_walls[robot_x][robot_y] |= (1U << dir_right);
        int8_t nx = robot_x + dx[dir_right];
        int8_t ny = robot_y + dy[dir_right];
        if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
            maze_walls[nx][ny] |= (1U << ((dir_right + 2) % 4));
        }
    }
    if (wall_left) {
        maze_walls[robot_x][robot_y] |= (1U << dir_left);
        int8_t nx = robot_x + dx[dir_left];
        int8_t ny = robot_y + dy[dir_left];
        if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
            maze_walls[nx][ny] |= (1U << ((dir_left + 2) % 4));
        }
    }
}

/**
 * @brief Tinh lai khoang cach toi vung dich bang BFS Flood Fill.
 *        Vung dich la hinh chu nhat dong, bao gom ca min va max.
 */
void Maze_Flood_Fill(uint8_t target_min_x,
                     uint8_t target_min_y,
                     uint8_t target_max_x,
                     uint8_t target_max_y)
{
    uint16_t x;
    uint16_t y;

    for (x = 0U; x < MAZE_SIZE; x++)
    {
        for (y = 0U; y < MAZE_SIZE; y++)
            maze_dist[x][y] = DIST_INF;
    }

    q_head = 0U;
    q_tail = 0U;

    /* Khong cho phep vung dich vuot khoi ban do hoac min > max. */
    if (target_min_x > target_max_x || target_min_y > target_max_y ||
        target_max_x >= MAZE_SIZE || target_max_y >= MAZE_SIZE)
    {
        return;
    }

    /* Dua cac o dich vao queue voi khoang cach 0. */
    for (x = target_min_x; x <= target_max_x; x++)
    {
        for (y = target_min_y; y <= target_max_y; y++)
        {
            if (q_tail >= (MAZE_SIZE * MAZE_SIZE))
                return;

            maze_dist[x][y] = 0U;
            queue_x[q_tail] = (uint8_t)x;
            queue_y[q_tail] = (uint8_t)y;
            q_tail++;
        }
    }

    while (q_head < q_tail)
    {
        uint8_t cx = queue_x[q_head];
        uint8_t cy = queue_y[q_head];
        uint16_t cur_d;
        uint8_t d;

        q_head++;
        cur_d = maze_dist[cx][cy];

        for (d = 0U; d < 4U; d++)
        {
            int16_t nx;
            int16_t ny;
            uint8_t ux;
            uint8_t uy;

            /* Bo qua canh co tuong. */
            if ((maze_walls[cx][cy] & wall_bit_dir[d]) != 0U)
                continue;

            nx = (int16_t)cx + dx[d];
            ny = (int16_t)cy + dy[d];

            if (!Maze_Is_Inside(nx, ny))
                continue;

            ux = (uint8_t)nx;
            uy = (uint8_t)ny;

            /* Chi dua vao queue o chua duoc tham trong lan BFS nay. */
            if (maze_dist[ux][uy] == DIST_INF)
            {
                maze_dist[ux][uy] = (uint16_t)(cur_d + 1U);

                if (q_tail < (MAZE_SIZE * MAZE_SIZE))
                {
                    queue_x[q_tail] = ux;
                    queue_y[q_tail] = uy;
                    q_tail++;
                }
            }
        }
    }
}

/**
 * @brief Chon huong co distance nho nhat.
 *        Khi bang nhau, uu tien: di thang, re phai, re trai, quay dau.
 */
Direction_t Maze_Get_Best_Direction(void)
{
    uint16_t min_dist = DIST_INF;
    Direction_t best_dir = robot_dir;
    Direction_t check_order[4];
    uint8_t i;

    if (robot_x >= MAZE_SIZE || robot_y >= MAZE_SIZE)
        return robot_dir;

    check_order[0] = robot_dir;
    check_order[1] = (Direction_t)(((uint8_t)robot_dir + 1U) % 4U);
    check_order[2] = (Direction_t)(((uint8_t)robot_dir + 3U) % 4U);
    check_order[3] = (Direction_t)(((uint8_t)robot_dir + 2U) % 4U);

    for (i = 0U; i < 4U; i++)
    {
        uint8_t d = (uint8_t)check_order[i];
        int16_t nx;
        int16_t ny;
        uint16_t candidate_dist;

        if (d >= 4U)
            continue;

        if ((maze_walls[robot_x][robot_y] & wall_bit_dir[d]) != 0U)
            continue;

        nx = (int16_t)robot_x + dx[d];
        ny = (int16_t)robot_y + dy[d];

        if (!Maze_Is_Inside(nx, ny))
            continue;

        candidate_dist = maze_dist[(uint8_t)nx][(uint8_t)ny];

        if (candidate_dist < min_dist)
        {
            min_dist = candidate_dist;
            best_dir = check_order[i];
        }
    }

    return best_dir;
}

/** @brief Thuc thi mot buoc re va tien mot o. */
void Maze_Execute_Move(Direction_t next_dir)
{
    int8_t turn_diff;
    int16_t next_x;
    int16_t next_y;

    if (robot_x >= MAZE_SIZE || robot_y >= MAZE_SIZE)
        return;

    if ((uint8_t)next_dir >= 4U)
        return;

    /* Chan lenh di vao tuong da biet. */
    if ((maze_walls[robot_x][robot_y] & wall_bit_dir[(uint8_t)next_dir]) != 0U)
    {
        Motor_Short_Brake();
        return;
    }

    next_x = (int16_t)robot_x + dx[(uint8_t)next_dir];
    next_y = (int16_t)robot_y + dy[(uint8_t)next_dir];

    if (!Maze_Is_Inside(next_x, next_y))
    {
        Motor_Short_Brake();
        return;
    }

    turn_diff = (int8_t)next_dir - (int8_t)robot_dir;

    if (turn_diff == 1 || turn_diff == -3)
    {
        Turn_Right_90();
        Motion_Delay_MS(40U);
    }
    else if (turn_diff == -1 || turn_diff == 3)
    {
        Turn_Left_90();
        Motion_Delay_MS(40U);
    }
    else if (turn_diff == 2 || turn_diff == -2)
    {
        Turn_Around_180();
        Motion_Delay_MS(40U);
    }

    robot_dir = next_dir;
    Move_Forward_One_Cell();

    /* Cap nhat toa do sau khi ham di chuyen mot o ket thuc. */
    robot_x = (uint8_t)next_x;
    robot_y = (uint8_t)next_y;
}

bool Maze_Is_At_Goal(void)
{
    return (robot_x >= MAZE_GOAL_MIN && robot_x <= MAZE_GOAL_MAX &&
            robot_y >= MAZE_GOAL_MIN && robot_y <= MAZE_GOAL_MAX);
}

/**
 * @brief Tham hiem den vung dich bang Flood Fill.
 * @note Can goi Maze_Init() va khoi tao/bat IR truoc khi goi ham nay.
 */
void Maze_Explore_To_Goal(void)
{
    Maze_Flood_Fill(MAZE_GOAL_MIN, MAZE_GOAL_MIN,
                    MAZE_GOAL_MAX, MAZE_GOAL_MAX);

    while (!Maze_Is_At_Goal())
    {
        Direction_t next_dir;

        /* Cap nhat tuong tai o hien tai tu mau IR moi nhat. */
        Maze_Update_Walls();

        /* Tinh lai truong khoang cach sau khi cap nhat ban do. */
        Maze_Flood_Fill(MAZE_GOAL_MIN, MAZE_GOAL_MIN,
                        MAZE_GOAL_MAX, MAZE_GOAL_MAX);

        /* Neu khong co duong den dich trong ban do hien tai, dung an toan. */
        if (maze_dist[robot_x][robot_y] == DIST_INF)
        {
            Motor_Short_Brake();
            return;
        }

        next_dir = Maze_Get_Best_Direction();

        /* Bao ve truoc khi thuc thi: neu huong chon khong hop le, dung xe. */
        if ((uint8_t)next_dir >= 4U ||
            (maze_walls[robot_x][robot_y] & wall_bit_dir[(uint8_t)next_dir]) != 0U)
        {
            Motor_Short_Brake();
            return;
        }

        Maze_Execute_Move(next_dir);
        Motion_Delay_MS(30U);
    }

    /* Den vung dich. */
    Motor_Short_Brake();
    UI_All_LEDs_On();
}
