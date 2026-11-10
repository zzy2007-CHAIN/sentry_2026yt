//
// Created by LENOVO on 2026/9/6.
//
#include "bsp_dwt.h"
#include "cmsis_os.h"

/**
 * @brief SysTime 存储当前时间分解值
 * @brief CPU_FREQ_Hz 等存储 CPU 频率的不同单位表示
 * @brief CYCCNT_RountCount 用于记录 CYCCNT 寄存器溢出的次数（因为 CYCCNT 是 32 位，会溢出）
 * @brief CYCCNT_LAST 保存上一次读取的 CYCCNT 值，用于检测溢出

 * @brief CYCCNT64 是扩展的 64 位计数器，由 32 位溢出次数和当前计数值组合而成
 */
static DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
static uint64_t CYCCNT64;

/**
 * @brief 私有函数,用于检查DWT CYCCNT寄存器是否溢出,并更新CYCCNT_RountCount
 * @attention 此函数假设两次调用之间的时间间隔不超过一次溢出

 */
static void DWT_CNT_Update(void)
{
    // 1. 读当前 PRIMASK，保存中断状态
    uint32_t primask_state = __get_PRIMASK();

    // 2. 全局关中断（设置 PRIMASK=1）
    __disable_irq();  // 等价 __set_PRIMASK(1)

    volatile uint32_t cnt_now = DWT->CYCCNT;
    if (cnt_now < CYCCNT_LAST)
        CYCCNT_RountCount++;

    CYCCNT_LAST = cnt_now;

    // 3. 恢复之前的中断状态（不直接写0，避免嵌套问题）
    __set_PRIMASK(primask_state);

}
/** @brief 初始化 DWT
 * @param CPU_Freq_mHz CPU 频率（MHz）
 */
void DWT_Init(uint32_t CPU_Freq_mHz)
{
    /* 0xC5ACCE55 是 ARM 定义的解锁密钥 */
    DWT->LAR = 0xC5ACCE55;//解锁DWT(H7特有)

    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RountCount = 0;

    DWT_CNT_Update();
}
/**
 * @brief 计算自上次调用以来经过的时间（秒）
 * @param cnt_last 指向上次调用时的计数值的指针
 * @return 经过的时间（秒）
 */
float DWT_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = (static_cast<uint32_t>(cnt_now - *cnt_last)) / (static_cast<float>(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}
/**
 * @brief 上一个函数几乎相同，只是使用 double 类型和 (double) 转换，得到更高精度的结果。
 * @param cnt_last 指向上次调用时的计数值的指针
 * @return 经过的时间（秒）
 */
double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = (static_cast<uint32_t>(cnt_now - *cnt_last)) / (static_cast<double>(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}
/**
 * @brief 更新全局时间轴，将 64 位周期计数转换为秒、毫秒、微秒
 */
void DWT_SysTimeUpdate(void)
{
    uint32_t primask_state = __get_PRIMASK();
    __disable_irq();

    volatile uint32_t cnt_now = DWT->CYCCNT;

    if (cnt_now < CYCCNT_LAST)
        CYCCNT_RountCount++;
    CYCCNT_LAST = cnt_now;
//将 32 位溢出次数左移 32 位作为高 32 位，当前计数值作为低 32 位，组合成 64 位计数器。
//注意 CYCCNT_RountCount 是 32 位，左移 32 位需要先转换为 64 位，否则会溢出或未定义
    CYCCNT64 = ((uint64_t)CYCCNT_RountCount << 32) | (uint64_t)cnt_now;
//退出临界区
    __set_PRIMASK(primask_state);

    //除法很慢，不要放在锁里
    //整除得到整秒数
    SysTime.s  = CYCCNT64 / CPU_FREQ_Hz;
    //得到不足一秒的余数（周期数）
    uint64_t remainder = CYCCNT64 % CPU_FREQ_Hz;
    //余数除以每毫秒周期数，得到毫秒部分
    SysTime.ms = (uint16_t)(remainder / CPU_FREQ_Hz_ms);
    //余数对每毫秒周期数取模，再除以每微秒周期数，得到微秒部分
    SysTime.us = (uint16_t)((remainder % CPU_FREQ_Hz_ms) / CPU_FREQ_Hz_us);
}

float DWT_GetTimeline_s(void)
{
    //调用 DWT_SysTimeUpdate() 确保时间最新
    DWT_SysTimeUpdate();
    //组合成浮点数秒
    //注意 SysTime.ms 是 uint16_t，
    //乘以 0.001f 时会被提升为 float，同理 SysTime.us。最终结果是 float
    float DWT_Timelinef32 = SysTime.s + SysTime.ms * 0.001f + SysTime.us * 0.000001f;

    return DWT_Timelinef32;
}
/**
 * @brief 类似，返回毫秒为单位的浮点数。
* 注意 SysTime.s * 1000 中 SysTime.s 是 uint32_t，乘以 1000 是整数乘法，
然后与 SysTime.ms（uint16_t）相加，结果可能是 uint32_t 或 int，
再与 SysTime.us * 0.001f（float）相加，最终提升为 float。
 * @return 时间（毫秒）
 */
float DWT_GetTimeline_ms(void)
{
    DWT_SysTimeUpdate();

    float DWT_Timelinef32 = SysTime.s * 1000 + SysTime.ms + SysTime.us * 0.001f;

    return DWT_Timelinef32;
}
/**
 * @brief 返回微秒为单位的 64 位整数时间轴。
 * @return 时间（微秒）
 */
uint64_t DWT_GetTimeline_us(void)
{
    DWT_SysTimeUpdate();

    uint64_t DWT_Timelinef32 = SysTime.s * 1000000 + SysTime.ms * 1000 + SysTime.us;

    return DWT_Timelinef32;
}

/*延时指定秒数
 * @param Delay 延时时间，单位为秒
 * @attention 该函数不受中断是否开启的影响,可以在临界区和关闭中断时使用
 * @note 禁止在__disable_irq()和__enable_irq()之间使用HAL_Delay()函数,应使用本函数,同时一定不要延时超过3.8s，否则CYCCNT溢出后定时会不准确
 */
void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((int32_t)(DWT->CYCCNT - tickstart) < (int32_t)(wait * CPU_FREQ_Hz));//使用int特性处理溢出问题
}

/**
 * @brief 延时指定毫秒数
 * @param Delay 延时时间，单位为毫秒
 * @attention 该函数不受中断是否开启的影响,可以在临界区和关闭中断时使用
 * @note 禁止在__disable_irq()和__enable_irq()之间使用HAL_Delay()函数,应使用本函数,同时一定不要延时超过3.8s，否则CYCCNT溢出后定时会不准确
 */
void DWT_Delay_ms(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;
    while ((int32_t)(DWT->CYCCNT - tickstart) < (int32_t)(wait * CPU_FREQ_Hz_ms));
}

/**
 * @brief 延时指定微秒数
 * @param Delay 延时时间，单位为微秒
 * @attention 该函数不受中断是否开启的影响,可以在临界区和关闭中断时使用
 * @note 禁止在__disable_irq()和__enable_irq()之间使用HAL_Delay()函数,应使用本函数,同时一定不要延时超过3.8s，否则CYCCNT溢出后定时会不准确
 */
void DWT_Delay_us(uint32_t Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    uint32_t wait = Delay;
    while ((int32_t)(DWT->CYCCNT - tickstart) < (int32_t)(wait * CPU_FREQ_Hz_us));

}
