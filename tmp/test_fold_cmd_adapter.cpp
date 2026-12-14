#include <array>
#include <cmath>
#include <cstdint>
#include <cassert>
#include <iostream>
constexpr float PI=3.14159265358979323846f;
namespace FSi6XConfig { enum{SWA,SWB,SWC,SWD}; enum{SWITCH_LOW,SWITCH_MID,SWITCH_HIGH}; struct Output{std::array<uint8_t,4> switch_position{}; bool is_online=true;}; }
namespace I6xControl {constexpr uint8_t kUp=FSi6XConfig::SWITCH_LOW,kDown=FSi6XConfig::SWITCH_HIGH;}
struct MotorStub {
 bool enabled=false,ready=true,online=true; float angle=0,target=0;
 void InitRobotControl(){} void Init(){} bool IsRobotControlInitialized(){return true;} bool IsInitialized(){return true;}
 void SetEnable(bool x){enabled=x;} bool IsEnabled(){return enabled;} void RunControl(){}
 bool IsOnline(){return online;} bool IsReady(){return ready;} uint8_t GetMotorState(){return 0;}
 float GetRealSpeed(){return 0;} float GetRelativeAngle(){return angle;} float GetTargetAngle(){return target;}
 void SetTargetAngle(float x){target=x;} bool SetCurrentAsZero(){angle=0;target=0;return true;}
 bool SetAngleLimits(float,float,float){return true;}
};
struct Dpicth {static MotorStub& Instance(){static MotorStub x;return x;}};
struct Xpicth {static MotorStub& Instance(){static MotorStub x;return x;}};
struct Xyaw {static MotorStub& Instance(){static MotorStub x;return x;}};
void FoldCommandTaskStep(const FSi6XConfig::Output& rc, bool run,
                         bool fold_requested, float pitch_step_rad, float yaw_step_rad)
{
    const struct { const FSi6XConfig::Output& rc; bool run; } input{rc, run};
    auto& dpitch = Dpicth::Instance();
    auto& xpitch = Xpicth::Instance();
    auto& xyaw   = Xyaw::Instance();

    constexpr float DEG = PI / 180.0f;

    // 逆时针为正，顺时针为负。
    constexpr float PITCH_TARGET = -90.0f * DEG;
    constexpr float YAW_TARGET   = -100.0f * DEG;

    // 到位角度容差：±3°。
    constexpr float ARRIVE_ERROR = 5.0f * DEG;

    // 标零及 Xyaw 回零完成时的速度判断，单位 rad/s。
    constexpr float ZERO_SPEED_LIMIT = 0.20f;

    static bool calibrated = false;
    static bool waiting_for_b_up = true;
    static bool fault = false;
    static bool b_action_started = false;

    // 下拨流程：两轴 pitch 到位后，启动 Xyaw。
    static bool yaw_fold_started = false;
    static bool manual_ready = false;

    // 拨回流程：先等待 Xyaw 回零，再让两轴 pitch 回零。
    static bool returning = false;
    static bool yaw_home_done = false;

    static float dpitch_hold = 0.0f;
    static float xpitch_hold = 0.0f;

    dpitch.InitRobotControl();
    xpitch.InitRobotControl();
    xyaw.Init();

    const auto stop_all = [&]()
    {
        dpitch.SetEnable(false);
        xpitch.SetEnable(false);
        xyaw.SetEnable(false);

        dpitch.RunControl();
        xpitch.RunControl();
        xyaw.RunControl();

        yaw_fold_started = false;
        returning = false;
        yaw_home_done = false;
        b_action_started = false;
        manual_ready = false;
    };

    if (!dpitch.IsRobotControlInitialized() ||
        !xpitch.IsRobotControlInitialized() ||
        !xyaw.IsInitialized())
    {
        stop_all();
        return;
    }

    const uint8_t b =
        input.rc.switch_position[FSi6XConfig::SWB];

    const bool b_up   = b == I6xControl::kUp;
    const bool b_down = fold_requested && b == I6xControl::kDown;

    // 遥控失联、急停或 B 档位无效：停止三轴。
    if (!input.rc.is_online ||
        !input.run ||
        (!b_up && !b_down))
    {
        waiting_for_b_up = true;
        stop_all();
        return;
    }

    // 初次标零：机构应先放在定义的展开零位。
    // B 上位、三轴在线无故障且静止后，记录软件零位。
    if (!calibrated)
    {
        stop_all();

        const bool can_zero =
            b_up &&
            dpitch.IsOnline() &&
            xpitch.IsOnline() &&
            xyaw.IsOnline() &&
            dpitch.GetMotorState() == 0U &&
            xpitch.GetMotorState() < 0x08U &&
            xyaw.GetMotorState() < 0x08U &&
            std::isfinite(dpitch.GetRealSpeed()) &&
            std::isfinite(xpitch.GetRealSpeed()) &&
            std::isfinite(xyaw.GetRealSpeed()) &&
            std::fabs(dpitch.GetRealSpeed()) < ZERO_SPEED_LIMIT &&
            std::fabs(xpitch.GetRealSpeed()) < ZERO_SPEED_LIMIT &&
            std::fabs(xyaw.GetRealSpeed()) < ZERO_SPEED_LIMIT;

        if (!can_zero)
            return;

        // 必须按实际机械允许范围配置。
        // 带 1° 内侧余量后，有效范围为 -104°～+4°。
        if (!xyaw.SetAngleLimits(
                -105.0f * DEG,
                   105.0f * DEG,
                   1.0f * DEG))
        {
            return;
        }

        // 分别调用，确保三轴都会尝试标零。
        const bool dpitch_zero_ok = dpitch.SetCurrentAsZero();
        const bool xpitch_zero_ok = xpitch.SetCurrentAsZero();
        const bool xyaw_zero_ok   = xyaw.SetCurrentAsZero();

        calibrated =
            dpitch_zero_ok &&
            xpitch_zero_ok &&
            xyaw_zero_ok &&
            dpitch.IsReady() &&
            xpitch.IsReady() &&
            xyaw.IsReady();

        fault = !calibrated;

        // 标零完成后，下一周期再使能。
        return;
    }

    // 检查三轴反馈及驱动器状态。
    fault =
        !dpitch.IsReady() ||
        !xpitch.IsReady() ||
        !xyaw.IsReady() ||
        dpitch.GetMotorState() != 0U ||
        xpitch.GetMotorState() >= 0x08U ||
        xyaw.GetMotorState() >= 0x08U;

    if (fault)
    {
        calibrated = false;
        waiting_for_b_up = true;
        stop_all();
        return;
    }

    // 遥控或急停恢复后，先要求 B 回上位。
    if (waiting_for_b_up)
    {
        stop_all();

        if (!b_up)
            return;

        waiting_for_b_up = false;
    }

    // 首次下拨 B，才启动动作流程。
    if (b_down)
    {
        b_action_started = true;
    }

    // 首次下拨前，三轴持续保持软件零位。
    if (!b_action_started)
    {
        dpitch.SetEnable(true);
        xpitch.SetEnable(true);
        xyaw.SetEnable(true);

        dpitch.SetTargetAngle(0.0f);
        xpitch.SetTargetAngle(0.0f);
        xyaw.SetTargetAngle(0.0f);

        dpitch.RunControl();
        xpitch.RunControl();
        xyaw.RunControl();

        fault =
            !dpitch.IsEnabled() ||
            !xpitch.IsEnabled() ||
            !xyaw.IsEnabled();

        if (fault)
        {
            waiting_for_b_up = true;
            stop_all();
        }

        return;
    }
    // 到位前不采用命令层的手动增量。
    const bool manual_allowed = b_down && manual_ready;
    const bool manual_xyaw = manual_allowed && std::isfinite(yaw_step_rad);
    const bool manual_xpitch = manual_allowed && std::isfinite(pitch_step_rad);

    float dpitch_target;
    float xpitch_target;

    if (b_down)
    {
        // 下拨：两轴 pitch 先转到 -90°。
        returning = false;
        yaw_home_done = false;

        dpitch_target = PITCH_TARGET;
        xpitch_target = manual_ready? xpitch.GetTargetAngle(): PITCH_TARGET;
        if (manual_xpitch)
        {
            xpitch_target += pitch_step_rad;
        }
    }
    else
    {
        manual_ready = false;
        // 刚拨回上位，记录两轴当前位置用于保持。
        if (!returning)
        {
            returning = true;
            yaw_home_done = false;
            yaw_fold_started = false;

            dpitch_hold = dpitch.GetRelativeAngle();
            xpitch_hold = xpitch.GetRelativeAngle();
        }

        // 拨回：Xyaw 先回到软件零位。
        xyaw.SetEnable(true);
        xyaw.SetTargetAngle(0.0f);
        xyaw.RunControl();

        // Xyaw 接近零位且基本停止，才释放 pitch 回零。
        if (!yaw_home_done &&
            xyaw.IsEnabled() &&
            std::fabs(xyaw.GetRelativeAngle()) <= ARRIVE_ERROR &&
            std::fabs(xyaw.GetRealSpeed()) < ZERO_SPEED_LIMIT)
        {
            yaw_home_done = true;
        }

        dpitch_target = yaw_home_done ? 0.0f : dpitch_hold;
        xpitch_target = yaw_home_done ? 0.0f : xpitch_hold;
    }

    // 两轴 pitch 持续使用 MIT 位置控制。
    dpitch.SetEnable(true);
    xpitch.SetEnable(true);

    dpitch.SetTargetAngle(dpitch_target);
    xpitch.SetTargetAngle(xpitch_target);

    dpitch.RunControl();
    xpitch.RunControl();

    if (b_down)
    {
        // 两轴 pitch 都接近 -90° 后，锁定启动 Xyaw。
        if (!yaw_fold_started)
        {
            const bool dpitch_arrived =
                std::fabs(dpitch.GetRelativeAngle() -
                          dpitch_target) <= ARRIVE_ERROR;

            const bool xpitch_arrived =
                std::fabs(xpitch.GetRelativeAngle() -
                          xpitch_target) <= ARRIVE_ERROR;

            if (dpitch.IsEnabled() &&
                xpitch.IsEnabled() &&
                dpitch_arrived &&
                xpitch_arrived)
            {
                yaw_fold_started = true;
            }
        }

        // Pitch 未到位时保持 Xyaw 零位；
        // 到位后转到 -100° 并保持。
        float xyaw_target = yaw_fold_started ? YAW_TARGET : 0.0f;

if (manual_ready)
{
    xyaw_target = xyaw.GetTargetAngle();

    if (manual_xyaw)
    {
        xyaw_target += yaw_step_rad;
    }
}

xyaw.SetEnable(true);
xyaw.SetTargetAngle(xyaw_target);
xyaw.RunControl();

// 三轴到达折叠位置后，下一周期开始接受手动输入。
if (!manual_ready && yaw_fold_started &&
    dpitch.IsEnabled() && xpitch.IsEnabled() && xyaw.IsEnabled() &&
    std::fabs(dpitch.GetRelativeAngle() - PITCH_TARGET) <= ARRIVE_ERROR &&
    std::fabs(xpitch.GetRelativeAngle() - PITCH_TARGET) <= ARRIVE_ERROR &&
    std::fabs(xyaw.GetRelativeAngle() - YAW_TARGET) <= ARRIVE_ERROR &&
    std::fabs(xyaw.GetRealSpeed()) < ZERO_SPEED_LIMIT)
{
    manual_ready = true;
}
    }

    // 任意一轴未通过输出保护，则停止三轴。
    fault =
        !dpitch.IsEnabled() ||
        !xpitch.IsEnabled() ||
        !xyaw.IsEnabled();

    if (fault)
    {
        waiting_for_b_up = true;
        stop_all();
    }
}


int main(){
 using namespace FSi6XConfig;
 Output rc; auto& dp=Dpicth::Instance();auto& xp=Xpicth::Instance();auto& yaw=Xyaw::Instance();
 const float p=-PI/2,y=-100*PI/180;
 FoldCommandTaskStep(rc,true,false,0,0); FoldCommandTaskStep(rc,true,false,0,0);
 rc.switch_position[SWB]=SWITCH_HIGH;
 FoldCommandTaskStep(rc,true,true,0.1f,0.1f);
 assert(std::fabs(dp.target-p)<1e-5&&std::fabs(xp.target-p)<1e-5&&yaw.target==0);
 dp.angle=p;xp.angle=p;
 FoldCommandTaskStep(rc,true,true,0.1f,0.1f);
 assert(std::fabs(yaw.target-y)<1e-5&&std::fabs(xp.target-p)<1e-5);
 yaw.angle=y;
 FoldCommandTaskStep(rc,true,true,0.1f,0.1f);
 assert(std::fabs(yaw.target-y)<1e-5&&std::fabs(xp.target-p)<1e-5);
 FoldCommandTaskStep(rc,true,true,0.01f,-0.02f);
 assert(std::fabs(xp.target-p-0.01f)<1e-5&&std::fabs(yaw.target-y+0.02f)<1e-5);
 xp.angle=xp.target;yaw.angle=yaw.target;
 const float hold=xp.angle;
 rc.switch_position[SWB]=SWITCH_LOW;
 FoldCommandTaskStep(rc,true,false,0,0);
 assert(yaw.target==0&&std::fabs(xp.target-hold)<1e-5&&std::fabs(dp.target-p)<1e-5);
 yaw.angle=0;
 FoldCommandTaskStep(rc,true,false,0,0);
 assert(xp.target==0&&dp.target==0);
 FoldCommandTaskStep(rc,false,false,0,0);
 assert(!dp.enabled&&!xp.enabled&&!yaw.enabled);
 rc.switch_position[SWB]=SWITCH_HIGH;
 FoldCommandTaskStep(rc,true,true,0,0);
 assert(!dp.enabled&&!xp.enabled&&!yaw.enabled);
 std::cout<<"PASS: fold sequence, manual input gated until arrival, ordered return, offline stop and B-low rearm\n";
}