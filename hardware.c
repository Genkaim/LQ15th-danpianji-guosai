#include <REGX52.H>
#include <INTRINS.H>
#include <IIC.H>
sfr         AUXR        =           0x8E;
    sbit    TX         =           P1^0;
    sbit    RX         =           P1^1;

unsigned GetNE555() {
    TR0=0;
    return (TH0<<8)|TL0;
}
void StartNE555() {
    AUXR |= 0x80;
    TMOD &= 0xF0;
    TMOD |= 0x05;
    TL0 = 0x00;
    TH0 = 0x00;
    TF0 = 0;
    TR0 = 1;
}
unsigned char GetLightVoltage(){
    unsigned char temp;
    I2CStart();
    I2CSendByte(0x90);
    I2CWaitAck();
    I2CSendByte(0x01);
    I2CWaitAck();
    I2CStop();

    I2CStart();
    I2CSendByte(0x91);
    I2CWaitAck();
    I2CReceiveByte();
    I2CSendAck(0);
    temp = I2CReceiveByte();
    I2CSendAck(1);
    I2CStop();
    return (temp*50.0/255.0);
}
void Delay12us(void)    //@12.000MHz, STC15 1T mode
{
    unsigned char data i;

    _nop_();
    _nop_();
    _nop_();
    i = 52;
    while (--i);
}
/* 说明：STC15 默认 1T 模式，12MHz 下每机器周期 ≈ 0.083us。
   原 i=33 实际延迟仅 ~7us，导致 40kHz 偏移为 ~70kHz，换能器无法谐振。
   现 i=52, 加上 3 个 NOP，总延迟 ≈ 12.5us（40kHz 半周期）。
   如果仍不稳定，请微调 i 值（±5）。*/
/* HC-SR04 标准触发：单次 ≥10μs 高脉冲。
   原 8 周期方波 ~216μs，模块在发送期间就已开始测距，
   导致 ECHO 提前变高、定时器漏掉前沿，产生 ~4cm 固定负偏差。 */
void Transmit() {
    EA=0;
    TX=1;
    Delay12us();
    Delay12us();  /* ~25μs 高脉冲，远超 10μs 最低要求 */
    TX=0;
    EA=1;
}
/* 单次原始测距（不滤波），供内部使用。
   HC-SR04 标准时序：发出 ~25μs 触发脉冲 → 等 Echo 上升沿
   → 启动定时器 → 等 Echo 下降沿 → 读定时器。 */
static unsigned GetDistanceRaw() {
    unsigned t=0;
    unsigned short timeout;

    AUXR &= 0xBF;
    TMOD &= 0x0F;
    TMOD |= 0x10;
    TL1 = 0x00;
    TH1 = 0x00;
    TF1 = 0;
    TR1 = 0;

    Transmit();                  /* ~25μs 单脉冲触发 */

    timeout = 2000;
    while(RX==0 && --timeout);   /* 等 Echo 上升沿 */
    if(timeout == 0) return 0;

    TR1 = 1;                     /* 从上升沿开始计时 */
    while(RX==1 && TF1==0);      /* 等 Echo 下降沿 */
    TR1 = 0;

    if(TF1) { TF1=0; return 0; }
    t  = (TH1<<8) | TL1;
    t  = (t * 17UL) / 1000;
    return t;
}
#define DIST_FILTER_SZ  5
unsigned GetDistance() {
    static unsigned buf[DIST_FILTER_SZ] = {0};
    static unsigned char idx = 0, filled = 0;
    unsigned sortBuf[DIST_FILTER_SZ];
    unsigned char i, j, n;
    unsigned raw, tmp;

    raw = GetDistanceRaw();
    if (raw > 0 && raw < 400) {   /* 舍弃异常值（>4m 无意义） */
        buf[idx] = raw;
        idx = (idx + 1) % DIST_FILTER_SZ;
        if (filled < DIST_FILTER_SZ) filled++;
    }
    if (filled == 0) return 0;

    /* 冒泡排序取中值 */
    n = filled;
    for (i = 0; i < n; i++) sortBuf[i] = buf[i];
    for (i = 0; i < n - 1; i++) {
        for (j = 0; j < n - 1 - i; j++) {
            if (sortBuf[j] > sortBuf[j + 1]) {
                tmp = sortBuf[j];
                sortBuf[j] = sortBuf[j + 1];
                sortBuf[j + 1] = tmp;
            }
        }
    }
    return sortBuf[n / 2];
}
sfr P4 = 0xC0;
sbit COL1 = P4^4;sbit COL2 = P4^2;sbit COL3 = P3^5;
sbit ROW3 = P3^2;sbit ROW4 = P3^3;

// need 4 5 8 9 12 13
unsigned char ScanKeyboard(){
    unsigned char key=0;
    COL1=0; COL2=1; COL3=1;
    if(!ROW3) key=5;
    if(!ROW4) key=4;

    COL1=1; COL2=0; COL3=1;
    if(!ROW3) key=9;
    if(!ROW4) key=8;

    COL1=1; COL2=1; COL3=0;
    if(!ROW3) key=13;
    if(!ROW4) key=12;
    return key;
}
