#ifndef MODE_H
#define MODE_H

#include <stdint.h>

#include "voice.h"

/* 模式调度：停车、手动、循迹、弧线转向、方向、定距跟随、避障、环绕、泊车。 */

#define MODE_SPEED_MIN        250
#define MODE_SPEED_MAX        900
#define MODE_DEFAULT_GEAR     2

/* 语音左转/右转的一次性圆弧参数。 */
#define MODE_ARC_SPEED        450
#define MODE_ARC_TURN         300
#define MODE_ARC_MS           650U

/*
 * 超声波扫描方向跟随（语音“开始方向跟随”进入）。
 *
 * 舵机在车前扇区左右扫描，每个角度停稳后主动测距一次：
 *   - 取有效范围内最近回波的所在角度作为目标方向；
 *   - 目标在左：turn < 0，小车低速左弯；
 *   - 目标在右：turn > 0，小车低速右弯；
 *   - 居中：turn = 0，小车低速直行；
 *   - 距离只用于筛选目标和安全停车，不控制前进/后退速度；
 *   - 回波必须在 TARGET_MIN_MM～TARGET_MAX_MM 内才当作候选目标；
 *   - 启动或恢复需要目标 >= RESUME_ABOVE_MM；
 *   - 正常前进中目标 < STOP_BELOW_MM 进入停车状态；
 *   - 目标近到 4～10 cm：改为后退，已触发后退后保持到 15 cm 以上；
 *   - 15～20 cm 为回差区：停在这里不再起步，等手退到 20 cm 外再继续。
 *
 * 方向约定：
 *   - 扫描位置 0..4 固定按“左端 -> 右端”排列，120° 为逻辑左、60° 为逻辑右；
 *   - 实测 120° 若指向车右，改 servo.h 的 SERVO_REVERSE 为 1；
 *   - 若舵机方向正确但车反而转错，再把 BEARING_REVERSE 改为 1。
 */
#define MODE_FOLLOW_DIR_SCAN_POINTS          5U
#define MODE_FOLLOW_DIR_SCAN_START_DEG       120U
#define MODE_FOLLOW_DIR_SCAN_END_DEG         60U
#define MODE_FOLLOW_DIR_SCAN_STEP_DEG        15U
#define MODE_FOLLOW_DIR_CENTER_DEG           90U
#define MODE_FOLLOW_DIR_BEARING_REVERSE      0U

#define MODE_FOLLOW_DIR_SETTLE_MS            80U
#define MODE_FOLLOW_DIR_SAMPLE_TIMEOUT_MS    80U
/* 目标检测窗口：4～70 cm；留 1 cm 余量确保 5 cm 能可靠触发后退。 */
#define MODE_FOLLOW_DIR_TARGET_MIN_MM        40U
#define MODE_FOLLOW_DIR_TARGET_MAX_MM        700U
/* 运行回差：低于 15 cm 停车；重新回到 20 cm 以上才恢复。 */
#define MODE_FOLLOW_DIR_STOP_BELOW_MM        150U
#define MODE_FOLLOW_DIR_RESUME_ABOVE_MM      200U
/* 5～10 cm 近距保护：后退，距离回到 15 cm 以上后解除。 */
#define MODE_FOLLOW_DIR_REVERSE_AT_MM        100U
#define MODE_FOLLOW_DIR_REVERSE_UNTIL_MM     150U
#define MODE_FOLLOW_DIR_REVERSE_SPEED        180

/* 先给低速基础速度；若地面阻力大起不来，再逐步调大。 */
#define MODE_FOLLOW_DIR_BASE_SPEED           200
#define MODE_FOLLOW_DIR_TURN_PER_DEG         6
/* 200 - 160 = 40，与循迹内侧轮下限一致，方向跟随不走成单轮反转。 */
#define MODE_FOLLOW_DIR_TURN_MAX             160
#define MODE_FOLLOW_DIR_TURN_DEADBAND_DEG    5

/*
 * 超声波定距直线跟随（语音“开始定距跟随”进入）。
 *
 * 舵机固定回中，只测正前方距离，目标距离 30 cm：
 *   - 30 ± 3 cm：停车保持；
 *   - 33～50 cm：正常速度前进；
 *   - 超过 50 cm：随距离逐步提速，到 2.5 m 达到最高速度；
 *   - 小于 27 cm：后退让开，越近后退越快；
 *   - 超过 3 m、距离小于 3 cm 或连续 350 ms 无有效回波：停车等待。
 *
 * HC-SR04 标称量程 4 m，但手和小纸板在 4 m 处回波较弱，默认用 3 m 更稳；
 * 如果使用大块平整纸板，可把 MODE_FOLLOW_DIST_MAX_MM 改为 4000U。
 */
#define MODE_FOLLOW_DIST_TARGET_MM           300U
#define MODE_FOLLOW_DIST_DEADBAND_MM         30U
#define MODE_FOLLOW_DIST_MIN_MM              30U
#define MODE_FOLLOW_DIST_MAX_MM              3000U

#define MODE_FOLLOW_DIST_NORMAL_FROM_MM      500U
#define MODE_FOLLOW_DIST_RAMP_MM             2000U
#define MODE_FOLLOW_DIST_NORMAL_SPEED        220
#define MODE_FOLLOW_DIST_FAST_SPEED          520
#define MODE_FOLLOW_DIST_REVERSE_MIN_SPEED   200
#define MODE_FOLLOW_DIST_REVERSE_MAX_SPEED   280

/*
 * 实际速度超过正常速度时播报一次“我来啦”。已播报后须回到正常速度并
 * 保持 NORMAL_MS，且距上一声满 MIN_INTERVAL_MS，才允许下一次提速播报。
 */
#define MODE_FOLLOW_DIST_PROMPT_NORMAL_MS        600U
#define MODE_FOLLOW_DIST_PROMPT_MIN_INTERVAL_MS  1500U

#define MODE_FOLLOW_DIST_SETTLE_MS           80U
#define MODE_FOLLOW_DIST_LOST_MS             350U

/*
 * 超声波避障绕行（语音“开启避障”进入）。
 *
 * 没有陀螺仪和编码器，转向、绕行距离仍按时间估算：
 *   直行 -> 确认障碍 -> 扫左右 -> 向空侧弧线转出
 *   -> 前进时舵机盯住内侧纸箱，内侧清空后立即向反侧弧线回正
 *   -> 低速观察内侧确认纸箱已过
 *   -> 小角度向原车道回摆 -> 直行一小段 -> 回正继续直行。
 *
 * 回摆角度小于第一次绕行角度，目标是向原路线靠近而不是精确回线。
 * 内侧确认用于避免固定时间过短或过长；仍假设绕行区域没有第二个障碍物。
 * 下列速度和时长需按实车电池、地面和载重微调。
 */
/* 进入前方 23 cm 内并连续确认两次后才扫描绕行，避免过早躲避。 */
#define MODE_AVOID_TRIGGER_MM                230U
#define MODE_AVOID_CONFIRM_SAMPLES           2U
#define MODE_AVOID_SETTLE_MS                 80U
#define MODE_AVOID_SAMPLE_TIMEOUT_MS         80U
#define MODE_AVOID_SCAN_LEFT_DEG             120U
#define MODE_AVOID_SCAN_RIGHT_DEG            60U
#define MODE_AVOID_OPEN_MM                   3000U
#define MODE_AVOID_SIDE_MARGIN_MM            80U

#define MODE_AVOID_DRIVE_SPEED               220
#define MODE_AVOID_TURN_SPEED                360
#define MODE_AVOID_TURN_RATE                 260
#define MODE_AVOID_TURN_MS                   550U
#define MODE_AVOID_PASS_SPEED                280
/*
 * 转出后不再无条件直走 1200 ms：舵机转向纸箱所在的内侧，至少走
 * PASS_MIN_MS 后，只要内侧连续确认已清空就提前回正；PASS_MS 是传感器
 * 始终给不出清空信号时的最大兜底时间，避免比原流程走得更远。
 */
#define MODE_AVOID_PASS_MIN_MS               450U
#define MODE_AVOID_PASS_MS                   1200U

/*
 * 反向回正后先朝内侧看并直行：连续测不到 40 cm 内的纸箱才认为可以
 * 向原车道回摆；CLEAR_MIN_MS 是回正后到下一次转向之间的最短直行间隔，
 * 避免刚回正就立刻再次转向。仍看到近处纸箱时继续直行，最长等到 MAX_MS。
 */
#define MODE_AVOID_INNER_NEAR_MM             400U
#define MODE_AVOID_CLEAR_CONFIRM_SAMPLES     2U
#define MODE_AVOID_CLEAR_SPEED               200
#define MODE_AVOID_CLEAR_MIN_MS              1600U
#define MODE_AVOID_CLEAR_MAX_MS              3000U

/*
 * 小角度回摆，不再重复第一次的大角度和长距离。原 300 ms 的右转靠回
 * 原车道幅度偏小，实车反馈后增到 400 ms；随后的反向摆正共用这时长。
 * 右转靠回原车道后，先直行 RETURN_RUN_MS 再左转摆正。
 */
#define MODE_AVOID_RETURN_TURN_MS            400U
#define MODE_AVOID_RETURN_SPEED              220
#define MODE_AVOID_RETURN_RUN_MS             1500U

/*
 * 循迹中的避障辅助（循迹时语音“开启避障”进入）。
 *
 * 仍然以四路红外循迹为主：前方无遮挡时 Line_Update() 照常驱动电机；
 * 沿用独立避障的 23 cm / 连续两次确认阈值；确认后暂时由避障流程
 * 接管电机并保留红外采样。
 * 纸箱通过后，朝原线所在的一侧低速画弧回找；任意探头重新压到黑线，
 * 立即由循迹模块接管电机，由其 RECOVER 流程低速摆正后恢复正常循迹；
 * 避障辅助保持开启，可继续监测后续障碍。
 *
 * 独立“开启避障”仍走 MODE_AVOID，不复用这里的找线结束条件。
 */
#define MODE_LINE_AVOID_SEARCH_SPEED         180
#define MODE_LINE_AVOID_SEARCH_TURN_RATE     140
#define MODE_LINE_AVOID_FIND_TIMEOUT_MS      6000U

/*
 * 超声波环绕障碍（语音“开始环绕障碍”进入）。
 *
 * 第一版仍使用单个舵机超声波和定时差速行驶：
 *   接近纸箱 -> 右转到纸箱前方横向车道 -> 横移到纸箱右侧
 *   -> 左转对齐纸箱右边并让纸箱位于左侧 -> 连续左转绕过四个箱角
 *   -> 回到入口横移后的位置 -> 向右转至背对纸箱离开。
 *
 * 接近和离开阶段持续测前方；沿内侧行驶时以 120° 斜向监测近距离障碍。
 * 转向、直行段和角数均按标定时间推进；斜向回波丢失不能证明已经绕好，
 * 也不能证明发生碰撞，因此不因没收到回波而停车。只有连续测到过近的
 * 有效回波、接近超时或出口前方有障碍时才停车保护。
 *
 * 前两段仍按时间走；从绕完第二角后的直行段开始，如果 120° 方向先稳定
 * 看到纸箱、后来连续丢失，就提前准备转入下一角，避免固定时间走得过远。
 * 斜波束会在到达箱角前先离开箱边，所以丢失后仍直行 LEAD_MS 补偿距离。
 * 若整个直行段没有建立过内侧目标，则仍用该段的 *_MS 作为兜底时间。
 *
 * 入口对齐和四个角的左转分别保存时间，便于单独校正某个角的角度；
 * 这些仍是定时开环转弯，不代表精确 90°。第四角完成左转后，先沿当前
 * 方向直行 EXIT_GAP_MS，再右转驶离，避免两个反向转弯紧挨在一起。
 *
 * 当前没有陀螺仪和编码器。下面所有 *_MS 都要按实车电池、地面、纸箱
 * 大小和摆放位置标定。若车还没到角或已经越过，只改对应的那一段。
 */
#define MODE_ORBIT_APPROACH_SPEED             200
#define MODE_ORBIT_APPROACH_MAX_MS            8000U
#define MODE_ORBIT_APPROACH_TRIGGER_MM        380U
#define MODE_ORBIT_APPROACH_CONFIRM_SAMPLES   2U
#define MODE_ORBIT_APPROACH_CHECK_TRIES       3U
#define MODE_ORBIT_ENTRY_SAFE_MIN_MM          140U
#define MODE_ORBIT_ENTRY_MAX_MM               600U

#define MODE_ORBIT_SETTLE_MS                  100U
#define MODE_ORBIT_SAMPLE_TIMEOUT_MS          80U
#define MODE_ORBIT_INNER_LEFT_DEG             120U
#define MODE_ORBIT_INNER_PRESENT_MIN_MM       60U
#define MODE_ORBIT_INNER_PRESENT_MAX_MM       1000U
#define MODE_ORBIT_INNER_TURN_FROM_LEG        2U
#define MODE_ORBIT_INNER_MIN_RUN_MS           250U
#define MODE_ORBIT_INNER_LOST_SAMPLES         3U
#define MODE_ORBIT_INNER_TURN_LEAD_MS         250U

#define MODE_ORBIT_TURN_SPEED                 360
#define MODE_ORBIT_TURN_RATE                  260
#define MODE_ORBIT_ENTRY_TURN_MS              550U
#define MODE_ORBIT_ALIGN_TURN_MS              550U
#define MODE_ORBIT_CORNER1_TURN_MS            550U
/* 第二角实车反馈原 550 ms 明显不足 90°，先用 700 ms 试标定。 */
#define MODE_ORBIT_CORNER2_TURN_MS            700U
#define MODE_ORBIT_CORNER3_TURN_MS            550U
/* 第四角也是同一种左转弧线，先按第二角的试验值 700 ms 测试。 */
#define MODE_ORBIT_CORNER4_TURN_MS            700U
#define MODE_ORBIT_EXIT_TURN_MS               550U

#define MODE_ORBIT_SIDE_SPEED                 240
/* 入口右转后先横向走这一段，再左转对齐纸箱右侧。 */
#define MODE_ORBIT_ENTRY_CROSS_MS             400U
/*
 * 对齐后依次沿纸箱右、上、左、下四条边行驶。
 * 理想闭环时第一条与第三条相近、第二条与第四条相近，仍分别保留微调。
 */
#define MODE_ORBIT_SIDE_MS_FIRST              1400U
#define MODE_ORBIT_SIDE_MS_SECOND             1400U
#define MODE_ORBIT_SIDE_MS_THIRD              1400U
#define MODE_ORBIT_SIDE_MS_FOURTH             1400U
/* 第四角左转结束后，直行这么久再执行出口右转。 */
#define MODE_ORBIT_EXIT_GAP_MS                600U

#define MODE_ORBIT_SIDE_TOO_CLOSE_MM          120U
#define MODE_ORBIT_SIDE_CLOSE_SAMPLES         2U

#define MODE_ORBIT_EXIT_SPEED                 220
#define MODE_ORBIT_EXIT_STOP_MM               180U
#define MODE_ORBIT_EXIT_CONFIRM_SAMPLES       2U

/*
 * 倒车入库与异侧出库（语音“倒车入库”进入）。
 *
 * 第一版是纯动作演示，不识别车位、不使用超声波：
 *   继续前进 -> 停稳换向 -> 倒车并转向 -> 倒车直行 -> 停 3 s
 *   -> 通知 ASR-PRO 播报“出库” -> 等 0.5 s -> 前进直行出位
 *   -> 前进转向 -> 直行一小段 -> 停车回空闲。
 *
 * 以进入前直行方向为基准，选择右侧车位：倒车弧线让车头转到与原方向
 * 约 +90°，车头指向原直线；出库前进时向左转约 90°，最终方向约为
 * 原方向的 +180°。所有 *_MS 都是待实车标定的初始值。
 */
#define MODE_PARK_FORWARD_SPEED               220
#define MODE_PARK_FORWARD_MS                  1200U
#define MODE_PARK_REVERSE_SETTLE_MS           200U
#define MODE_PARK_REVERSE_SPEED               360
#define MODE_PARK_REVERSE_TURN                260
/* 700 ms 实车入库略超过 90°，与出库弧线统一先用 630 ms 试标定。 */
#define MODE_PARK_REVERSE_ARC_MS              630U
#define MODE_PARK_REVERSE_STRAIGHT_SPEED      220
#define MODE_PARK_REVERSE_STRAIGHT_MS         800U
#define MODE_PARK_HOLD_MS                     3000U
#define MODE_PARK_SPEAK_WAIT_MS               500U
#define MODE_PARK_EXIT_FORWARD_SPEED          220
/* 播报后先直行出位，实车 600 ms 偏长，先缩到 300 ms。 */
#define MODE_PARK_EXIT_FORWARD_MS             300U
#define MODE_PARK_EXIT_TURN_SPEED             360
#define MODE_PARK_EXIT_TURN_RATE              260
/* 出库左转实车微调：760 ms 基础上再增加 5 ms。 */
#define MODE_PARK_EXIT_ARC_MS                 765U
#define MODE_PARK_EXIT_STRAIGHT_SPEED         220
#define MODE_PARK_EXIT_STRAIGHT_MS            1200U

typedef enum
{
  MODE_IDLE = 0,
  MODE_MANUAL,
  MODE_LINE,
  MODE_LINE_AVOID,
  MODE_ARC,
  MODE_FOLLOW_DIR,
  MODE_FOLLOW_DIST,
  MODE_AVOID,
  MODE_ORBIT,
  MODE_PARK,
  MODE_COUNT
} Car_Mode_t;

void Mode_Init(void);
void Mode_Set(Car_Mode_t mode);
void Mode_Update(void);
void Mode_HandleVoice(Voice_Id_t id);
void Mode_SetGear(uint8_t gear);

/*
 * 当前模式是否自行控制超声波采样和舵机朝向。
 * 供独立的调试提示判断能否补发测距请求；它不会改变模式或驱动电机。
 */
uint8_t Mode_IsUltrasonicActive(void);

#endif
