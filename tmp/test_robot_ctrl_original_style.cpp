#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
constexpr float PI=3.14159265358979323846f, RAD_2_DEGREE=180.0f/PI;
namespace FSi6XConfig {
enum {RIGHT_X,RIGHT_Y,LEFT_Y,LEFT_X,VRA,VRB};
enum {SWA,SWB,SWC,SWD};
enum {SWITCH_LOW,SWITCH_MID,SWITCH_HIGH};
struct Output { std::array<int16_t,6> channel{}; std::array<uint8_t,4> switch_position{}; bool is_online=false; };
}
namespace I6xControl {
constexpr float kMoveSpeed=1500, kSpinSpeed=4, kDyawSpeed=4.5f, kXyawSpeed=1.5f,kPitchSpeed=1.5f;
constexpr float kForwardSign=1,kLeftSign=-1,kXyawSign=-1,kPitchSign=1;
}
enum {SHOOT_OFF,SHOOT_ON,FRICTION_OFF=0,FRICTION_ON=1};
enum {CHASSIS_ZERO_FORCE,CHASSIS_ROTATE,CHASSIS_NO_FOLLOW};
enum {GIMBAL_ZERO_FORCE,GIMBAL_GYRO_MODE};
enum {ZERO_MODE,TRACK_MODE};
enum Ctrl_Mode_e {RC_Ctrl,UC_Ctrl};
FSi6XConfig::Output rc_data;
bool remote_online=true,referee_received=true;
uint32_t last_referee_tick=1000, now=1000;
float cmd_dt=0.001f;
Ctrl_Mode_e ctrl_mode=RC_Ctrl;
struct { int shoot_mode=0,friction_mode=0,fire_mode=0,isEnable_elevator=0; float shoot_rate=0,Xyaw_step_rad=0,Xpitch_step_rad=0; bool fold_requested=false; } func_cmd_send;
struct { int chassis_mode_send=0; float vx=0,vy=0,wz=0,advance_angle=0; } chassis_ctrl_buff;
struct { int Dyaw_mode=0,sentry_mode=0; float Dyaw_wz=0,Dyaw_angle=0; } gimbal_ctrl_buff;
struct { struct {float Dyaw=0;} gimbal_imu_data; } gimbal_fetch_data;
struct {bool game_progress=true;} ucs_game_62_fed;
int host_calls=0;
uint32_t HAL_GetTick(){return now;}
void UCS_CmdHandle(){++host_calls;}
float NormalizeDeg(float x){return std::remainder(x,360.0f);}
float Rocker(int16_t x){return x/100.0f;}
bool switch_is_low(uint8_t s){return s==FSi6XConfig::SWITCH_LOW;}
bool ValidRemoteSwitches(const FSi6XConfig::Output& r){
using namespace FSi6XConfig;
for(int i=0;i<4;++i) {const int s=r.switch_position[i];if(s!=SWITCH_LOW && s!=SWITCH_HIGH && !(i==SWC&&s==SWITCH_MID))return false;}
return true;
}
bool switch_is_high(uint8_t s){return s==FSi6XConfig::SWITCH_HIGH;}
bool switch_is_mid(uint8_t s){return s==FSi6XConfig::SWITCH_MID;}
float msp(float x,float lo,float hi,float a,float b){return (x-lo)*(b-a)/(hi-lo)+a;}void robot_ctrl(void) {  // 控制权切换与主控分发
    using namespace FSi6XConfig;
    const auto& sw = rc_data.switch_position;
    const Ctrl_Mode_e previous_mode = ctrl_mode;
    static bool remote_target_valid = false;

    // 保留原控制权切换位置，四拨杆全 HIGH 为上位机，其余组合为遥控。
    if (switch_is_high(sw[SWA]) && switch_is_high(sw[SWB]) &&
        switch_is_high(sw[SWC]) && switch_is_high(sw[SWD])) {
        ctrl_mode = UC_Ctrl;
    }
    else {
        ctrl_mode = RC_Ctrl;
    }
    func_cmd_send.Xyaw_step_rad = 0.0f;
    func_cmd_send.Xpitch_step_rad = 0.0f;

    if (ctrl_mode == RC_Ctrl) {  // 遥控器控制分支
        // 沿用原遥控分支的停火默认值；旋钮发射入口尚未接入本模块。
        func_cmd_send.friction_mode = FRICTION_OFF;
        func_cmd_send.shoot_mode = SHOOT_OFF;
        func_cmd_send.fire_mode = 0;
        func_cmd_send.shoot_rate = 0.0f;
        func_cmd_send.isEnable_elevator = 0;

        if (!remote_online || !ValidRemoteSwitches(rc_data) ||
            (switch_is_high(sw[SWA]) && switch_is_low(sw[SWB]) &&
             switch_is_low(sw[SWC]) && switch_is_high(sw[SWD]))) {
            // A高/B低/C低/D高：安全模式。
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            func_cmd_send.fold_requested = false;
            remote_target_valid = false;
        }
        else {
            if (!remote_target_valid || previous_mode != RC_Ctrl) {
                if (std::isfinite(gimbal_fetch_data.gimbal_imu_data.Dyaw)) {
                    gimbal_ctrl_buff.Dyaw_angle = gimbal_fetch_data.gimbal_imu_data.Dyaw;
                    remote_target_valid = true;
                }
            }
            if (switch_is_low(sw[SWB])) {
                func_cmd_send.fold_requested = false;  // B回 LOW：机构顺序回零
            }

            if (switch_is_low(sw[SWA]) && switch_is_high(sw[SWB]) &&
                switch_is_low(sw[SWD]) &&
                (switch_is_low(sw[SWC]) || switch_is_mid(sw[SWC]))) {  // 原升降测试 -> 折叠/小云台测试
                remote_target_valid = false; // 机构测试退出后从实际朝向重建大 yaw 目标
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
                gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_NO_FOLLOW;
                chassis_ctrl_buff.vx = 0.0f;
                chassis_ctrl_buff.vy = 0.0f;
                chassis_ctrl_buff.wz = 0.0f;

                if (switch_is_low(sw[SWC])) {  // A低/B高/C低/D低：先折叠，完成后控制 Xpitch
                    func_cmd_send.fold_requested = true;
                    func_cmd_send.Xpitch_step_rad = I6xControl::kPitchSign *
                        msp(Rocker(rc_data.channel[RIGHT_Y]), -1.0f, 1.0f,
                            -I6xControl::kPitchSpeed, I6xControl::kPitchSpeed) * cmd_dt;
                }
                else if (switch_is_mid(sw[SWC])) {  // A低/B高/C中/D低：折叠完成后控制 Xyaw
                    if (func_cmd_send.fold_requested) {
                        func_cmd_send.Xyaw_step_rad = I6xControl::kXyawSign *
                            msp(Rocker(rc_data.channel[RIGHT_Y]), -1.0f, 1.0f,
                                -I6xControl::kXyawSpeed, I6xControl::kXyawSpeed) * cmd_dt;
                    }
                }
            }
            else if (switch_is_high(sw[SWA]) && switch_is_low(sw[SWB]) &&
                     switch_is_low(sw[SWC]) && switch_is_low(sw[SWD])) {  // 原底盘测试 -> 小陀螺
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_ROTATE;
                chassis_ctrl_buff.advance_angle = 0.0f;
                chassis_ctrl_buff.wz = I6xControl::kSpinSpeed / (2.0f * PI);  // 圈/s
                chassis_ctrl_buff.vx = I6xControl::kForwardSign *
                    msp(Rocker(rc_data.channel[LEFT_Y]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                chassis_ctrl_buff.vy = I6xControl::kLeftSign *
                    msp(Rocker(rc_data.channel[LEFT_X]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_GYRO_MODE;
                gimbal_ctrl_buff.sentry_mode = TRACK_MODE;
            }
            else {  // 原跑图分支：富斯普通遥控
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_NO_FOLLOW;
                chassis_ctrl_buff.advance_angle = 0.0f;
                chassis_ctrl_buff.wz = 0.0f;
                chassis_ctrl_buff.vx = I6xControl::kForwardSign *
                    msp(Rocker(rc_data.channel[LEFT_Y]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                chassis_ctrl_buff.vy = I6xControl::kLeftSign *
                    msp(Rocker(rc_data.channel[LEFT_X]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_GYRO_MODE;
                gimbal_ctrl_buff.sentry_mode = TRACK_MODE;
            }

            // 保留原来的角度累加、回绕处理。使用当前工程实际的大 yaw 方向与速度。
            if (gimbal_ctrl_buff.Dyaw_mode == GIMBAL_GYRO_MODE && remote_target_valid) {
                gimbal_ctrl_buff.Dyaw_angle +=
                    msp(Rocker(rc_data.channel[RIGHT_X]), -1.0f, 1.0f,
                        -I6xControl::kDyawSpeed, I6xControl::kDyawSpeed) * cmd_dt * RAD_2_DEGREE;
                if (gimbal_ctrl_buff.Dyaw_angle >= 180.0f) {
                    gimbal_ctrl_buff.Dyaw_angle -= 360.0f;
                }
                else if (gimbal_ctrl_buff.Dyaw_angle <= -180.0f) {
                    gimbal_ctrl_buff.Dyaw_angle += 360.0f;
                }
            }
            else if (!remote_target_valid) {
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            }
        }
    }
    else if (ctrl_mode == UC_Ctrl) {  // 原上位机控制分支
        remote_target_valid = false;
        func_cmd_send.fold_requested = false;
        if (previous_mode != UC_Ctrl) {
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            func_cmd_send.shoot_mode = SHOOT_OFF;
            func_cmd_send.friction_mode = FRICTION_OFF;
            func_cmd_send.shoot_rate = 0.0f;
        }
        UCS_CmdHandle();
        if (!remote_online || !ValidRemoteSwitches(rc_data) || !referee_received ||
            HAL_GetTick()-last_referee_tick > 500U || !ucs_game_62_fed.game_progress) {
            func_cmd_send.shoot_mode = SHOOT_OFF;
            func_cmd_send.friction_mode = FRICTION_OFF;
            func_cmd_send.isEnable_elevator = 0;
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            gimbal_ctrl_buff.Dyaw_angle = gimbal_fetch_data.gimbal_imu_data.Dyaw;
        }
    }
}
using namespace FSi6XConfig;
void keys(int a,int b,int c,int d){rc_data.switch_position={uint8_t(a),uint8_t(b),uint8_t(c),uint8_t(d)};}
void reset(){remote_online=false;robot_ctrl();remote_online=true;ctrl_mode=RC_Ctrl;rc_data.channel={};}
int main(){
int count=0;
for(int a:{SWITCH_LOW,SWITCH_HIGH})for(int b:{SWITCH_LOW,SWITCH_HIGH})
for(int c:{SWITCH_LOW,SWITCH_MID,SWITCH_HIGH})for(int d:{SWITCH_LOW,SWITCH_HIGH}){
reset();keys(a,b,c,d);rc_data.channel[LEFT_Y]=100;rc_data.channel[LEFT_X]=50;const int calls=host_calls;robot_ctrl();
bool host=a==SWITCH_HIGH&&b==SWITCH_HIGH&&c==SWITCH_HIGH&&d==SWITCH_HIGH;
bool stop=a==SWITCH_HIGH&&b==SWITCH_LOW&&c==SWITCH_LOW&&d==SWITCH_HIGH;
bool spin=a==SWITCH_HIGH&&b==SWITCH_LOW&&c==SWITCH_LOW&&d==SWITCH_LOW;
assert((host_calls>calls)==host);
if(stop)assert(chassis_ctrl_buff.chassis_mode_send==CHASSIS_ZERO_FORCE&&chassis_ctrl_buff.vx==0);
else if(!host){ bool mechanism=a==SWITCH_LOW&&b==SWITCH_HIGH&&(c==SWITCH_LOW||c==SWITCH_MID)&&d==SWITCH_LOW; assert(chassis_ctrl_buff.chassis_mode_send==(spin?CHASSIS_ROTATE:CHASSIS_NO_FOLLOW));assert(std::fabs(chassis_ctrl_buff.vx-(mechanism?0.0f:1.5f))<1e-5f);assert(std::fabs(chassis_ctrl_buff.vy-(mechanism?0.0f:-0.75f))<1e-5f);}
++count;
}
reset();keys(SWITCH_HIGH,SWITCH_LOW,SWITCH_LOW,SWITCH_LOW);robot_ctrl();assert(chassis_ctrl_buff.wz>0);
keys(SWITCH_LOW,SWITCH_LOW,SWITCH_LOW,SWITCH_LOW);robot_ctrl();assert(chassis_ctrl_buff.wz==0);
reset();keys(SWITCH_LOW,SWITCH_HIGH,SWITCH_LOW,SWITCH_LOW);rc_data.channel[RIGHT_Y]=100;robot_ctrl();
assert(func_cmd_send.fold_requested&&func_cmd_send.Xpitch_step_rad>0&&func_cmd_send.Xyaw_step_rad==0);
keys(SWITCH_LOW,SWITCH_HIGH,SWITCH_MID,SWITCH_LOW);robot_ctrl();
assert(func_cmd_send.fold_requested&&func_cmd_send.Xyaw_step_rad<0&&func_cmd_send.Xpitch_step_rad==0);
keys(SWITCH_LOW,SWITCH_LOW,SWITCH_LOW,SWITCH_LOW);robot_ctrl();
assert(!func_cmd_send.fold_requested&&func_cmd_send.Xyaw_step_rad==0);
remote_online=false;robot_ctrl();assert(chassis_ctrl_buff.chassis_mode_send==CHASSIS_ZERO_FORCE);
reset();keys(SWITCH_MID,SWITCH_LOW,SWITCH_LOW,SWITCH_LOW);robot_ctrl();assert(chassis_ctrl_buff.chassis_mode_send==CHASSIS_ZERO_FORCE);
reset();keys(SWITCH_HIGH,SWITCH_HIGH,SWITCH_HIGH,SWITCH_HIGH);robot_ctrl();
chassis_ctrl_buff.vx=2;func_cmd_send.shoot_mode=SHOOT_ON;robot_ctrl();assert(chassis_ctrl_buff.vx==2&&func_cmd_send.shoot_mode==SHOOT_ON);
now+=501;robot_ctrl();assert(chassis_ctrl_buff.vx==0&&func_cmd_send.shoot_mode==SHOOT_OFF);
std::cout<<"PASS: "<<count<<" switch combinations and transition/offline/host-timeout cases\n";
}

