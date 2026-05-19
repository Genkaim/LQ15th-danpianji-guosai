#include <REGX52.H>
#include <INTRINS.H>
#include <MATH.H>
#include "HARDWARE.H"
#define PI 3.14
sfr         AUXR        =           0x8E;
sfr         CL          =           0xE9;
sfr         CCAP0L      =           0xEA;
sfr         CCON        =           0xD8;
    sbit    CF          =           CCON^7;
    sbit    CR          =           CCON^6;
    sbit    CCF0        =           CCON^0;
    sfr         CH          =           0xF9;
sfr         CCAP0H      =           0xFA;
sfr         CMOD        =           0xD9;
sfr         CCAPM0      =           0xDA;
sfr         T2H         =           0xD6;
sfr         T2L         =           0xD7;
unsigned char segData[8]={10, 10, 10, 10, 10, 10, 10, 10};
unsigned char segMode=0, _R=10;int _B=0;
unsigned ne555=0, distance=0;
unsigned char lightVoltage=0; unsigned char deviceMode=0;
bit isLight=0;
unsigned char code segTable[18] = {0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90, 0xFF, 
    0xBF, /*11 -*/
    0xC7, /*12 L*/
    0x89, /*13 H*/
    0x8E, /*14 F*/
    0x8C, /*15 P*/
    0x86, /*16 E*/
    0x88, /*17 A*/
};
struct coordinate {
    unsigned x;
    unsigned y;
}goal,now;
float nowX=0, nowY=0;
void TransmitChar(unsigned char x) {
    SBUF=x;
    while(TI==0);
    TI=0;
}
void TransmitString(unsigned char *p) {
    while(*p!='\0') {
        SBUF = *p++;
        while(TI==0);
        TI=0;
    }
}
unsigned value=1000, speed=0;
void PCA_Init(void)		//1毫秒@12.000MHz
{
    CCON = 0;
    CL = 0;
    CH = 0;
    CMOD = 0x00;//禁止溢出中断，设置时钟源
    CCAP0L = value;
    CCAP0H = value>>8;
    CCAPM0 = 0x49; //设置为16定时器模式
    value += 1000;
    CR = 1; //开始工作
    EA = 1;
}
bit willArrival=0;
void Uart1_Init(void)	//9600bps@12.000MHz
{
	SCON = 0x50;		//8位数据,可变波特率
	AUXR |= 0x01;		//串口1选择定时器2为波特率发生器
	AUXR |= 0x04;		//定时器时钟1T模式
	T2L = 0xC7;			//设置定时初始值
	T2H = 0xFE;			//设置定时初始值
	AUXR |= 0x10;		//定时器2开始计时
	ES = 1;				//使能串口1中断
}

/*
Data Style
R, B, lightVoltage: XY means X.Y (V,etc)
distance: XYZ means XYZ (cm)
speed: XYZ means XY.Z (cmps)
deviceMode: 0-available; 1-operation; 2-waiting
*/

bit runFlag=0;bit arrival=0;
void Init() {
    P2 = (P2&0x1F)|0xA0;
    P0_4=0; P0_6=0;
    P2 = (P2&0x1F)|0x80;
    P0=0xFF;
    P2 = (P2&0x1F);
}
/*
Data Style
B XY means XY
R, lightVoltage: XY means X.Y (V,etc)
distance: XYZ means XYZ (cm)
speed: XYZ means XY.Z (cmps)
deviceMode: 0-available; 1-operation; 2-waiting
*/
unsigned char rtMode=0;
unsigned char arrivalCnt=0;
void ProcessRtMode() {
    unsigned char posX[3]={0,0,0}, posY[3]={0,0,0};
    unsigned char i=0;
    bit leading = 0;
    if(!rtMode) return;
    if(rtMode==1) {
        posX[0] = now.x/100+'0';posX[1] = now.x/10%10+'0';posX[2] = now.x%10+'0';
        posY[0] = now.y/100+'0';posY[1] = now.y/10%10+'0';posY[2] = now.y%10+'0';
        TransmitChar('(');
        leading=1;
        for(i=0; i<3; i++) {
            if(leading && posX[i]=='0') continue;
            leading = 0;
            TransmitChar(posX[i]);
        }
        if(!now.x) TransmitChar('0');
        TransmitChar(',');
        leading = 1;
        for(i=0; i<3; i++) {
            if(leading && posY[i]=='0') continue;
            leading = 0;
            TransmitChar(posY[i]);
        }
        if(!now.y) TransmitChar('0');
        TransmitChar(')');
    }
    if(rtMode==2)  TransmitString("Idle");
    if(rtMode==3)  TransmitString("Busy");
    if(rtMode==4)  TransmitString("Wait");
    if(rtMode==5)  TransmitString("Got it");
    if(rtMode==6)  TransmitString("Error");
    rtMode=0;
}
void UpdateData() {
    static unsigned char ne555Cnt=0;
    unsigned temp=0;unsigned char i=0;
    temp = GetDistance();
    if(temp>=10) distance = temp;
    lightVoltage = GetLightVoltage();
    if(ne555Cnt>=10) {
        ne555 = GetNE555();
        StartNE555();ne555Cnt=0;
        /* speed 存储 V×10，故 PI*(_R/10)*ne555/100*10 = PI*_R*ne555/100, B*10 */
        if(PI*_R*ne555/100.0+_B*10 <= 0) speed=0;
        else speed=PI*_R*ne555/100.0+_B*10;
    }    
    if(distance<=30 && deviceMode==1) {deviceMode=2; willArrival=0;}
    if(segMode==0) {
        //init 
        segData[0]=12;segData[1]=segData[2]=segData[3]=10;segData[4]=11;segData[5]=segData[6]=segData[7]=10;
        if(deviceMode==0) {
            temp = now.x;i=3;if(!temp)segData[i]=0;while(temp){segData[i--]=temp%10;temp/=10;}
            temp = now.y;i=7;if(!temp)segData[i]=0;while(temp){segData[i--]=temp%10;temp/=10;}
        }
        else {
            temp = goal.x;i=3;if(!temp)segData[i]=0;while(temp){segData[i--]=temp%10;temp/=10;}
            temp = goal.y;i=7;if(!temp)segData[i]=0;while(temp){segData[i--]=temp%10;temp/=10;}
        }
    }

    if(segMode==1) {
        //init 
        segData[0]=16;segData[1]=segData[2]=segData[3]=segData[4]=segData[5]=segData[6]=segData[7]=10;
        if(deviceMode==0){
            segData[1]=2;segData[3]=segData[4]=segData[5]=segData[6]=segData[7]=11;
        }
        if(deviceMode==1) {
            segData[1]=1;
            temp = speed;i=7;while(temp){segData[i--]=temp%10;temp/=10;}
        }
        if(deviceMode==2) {
            segData[1]=3;
            temp = distance;i=7;while(temp){segData[i--]=temp%10;temp/=10;}
        }
    }

    if(segMode==2) {
        segData[0]=15;segData[1]=segData[2]=segData[3]=segData[4]=segData[5]=segData[6]=segData[7]=10;
        segData[2] = _R/10; segData[3] = _R%10;
        if(_B<=0) temp = _B*-1;
        else temp = _B;
        i=7;if(temp==0)segData[i]=0;
        while(temp){segData[i--]=temp%10;temp/=10;}
        if(_B<0) segData[i]=11;
    }
    /*
    if(rtMode) {
        if(rtMode==1) {
            posX[0] = now.x/100+'0';posX[1] = now.x/10%10+'0';posX[2] = now.x%10+'0';
            posY[0] = now.y/100+'0';posY[1] = now.y/10%10+'0';posY[2] = now.y%10+'0';
            TransmitChar('(');
            leading=1;
            for(i=0; i<3; i++) {
                if(leading && posX[i]=='0') continue;  // 只跳前导0
                leading = 0;
                TransmitChar(posX[i]);
            }
            if(!now.x) TransmitChar('0');
            TransmitChar(',');
            leading = 1;
            for(i=0; i<3; i++) {
                if(leading && posY[i]=='0') continue;
                leading = 0;
                TransmitChar(posY[i]);
            }
            if(!now.y) TransmitChar('0');
            TransmitChar(')');
        }
        //
rtMode string
2       Idle
3       Busy
4       Wait
5       Got it
6       Error
//
        if(rtMode==2)  TransmitString("Idle");
        if(rtMode==3)  TransmitString("Busy");
        if(rtMode==4)  TransmitString("Wait");
        if(rtMode==5)  TransmitString("Got it");
        if(rtMode==6)  TransmitString("Error");
        rtMode=0;
    }
    */
    ne555Cnt++;
}
/*
Data Style
R, B, lightVoltage: XY means X.Y (V,etc)
distance: XYZ means XYZ (cm)
speed: XYZ means XY.Z (cmps)
deviceMode: 0-available; 1-operation; 2-waiting
*/

void Forward(){
    float cos=0, sin=0, _distance, step;
    float dy=goal.y-nowY, dx=goal.x-nowX;
    if(deviceMode != 1) return;
    if(willArrival) {
        nowX = goal.x; nowY = goal.y;
        now.x = goal.x;now.y = goal.y; willArrival=0; deviceMode=0;
        if(segMode==1) {
            segData[0]=16;segData[1]=2;segData[2]=10;
            segData[3]=segData[4]=segData[5]=segData[6]=segData[7]=11;
        }
        arrival=1;return;
    }
    _distance = sqrt(dx*dx+dy*dy);
    step = (float)speed/100.0; /* speed=V*10, 每100ms走 V/10 = speed/100 cm */
    if(_distance<=step || _distance==0) {
        willArrival = 1;
        return;
    }

    sin=dy/_distance;
    cos=dx/_distance;
    nowX += step*cos;
    nowY += step*sin;
    if(nowX<0) nowX=0;
    if(nowY<0) nowY=0;
    now.x = nowX + 0.5;
    now.y = nowY + 0.5;

    dy=goal.y-nowY;dx=goal.x-nowX;
    _distance = sqrt(dx*dx+dy*dy);
    if(_distance<=step){
        willArrival = 1;
    }
}
void LED() {
    unsigned char temp=0xFF;
    static bit flag=0;
    if(deviceMode==1) temp&=~(0x01);
    if(deviceMode==2) {
        flag = !flag;
        if(flag)  temp&=~(0x01);
    }
    if(lightVoltage<=12 && deviceMode==1) temp&=~(0x02);
    if(arrival) {
        temp&=~(0x04);
        if(arrivalCnt>=30) arrival=0;
        arrivalCnt++;
    }
    else arrivalCnt=0;
    P2 = (P2&0x1F)|0x80;
    P0=temp;
    P2 = (P2&0x1F);
    if(deviceMode==1) {
        P2 = (P2&0x1F)|0xA0;
        P0_4=1; 
        P2 = (P2&0x1F);
    }
    else {
        P2 = (P2&0x1F)|0xA0;
        P0_4=0; 
        P2 = (P2&0x1F);
    }
}
unsigned _temp=0;
void main() {
    PCA_Init();Init();Uart1_Init();
    StartNE555();
    now.x=now.y=0;
    while(1) {
        if(runFlag) {
            runFlag=0;
            UpdateData();
            Forward();
            ProcessRtMode();
            LED();
        }
    }
}
void DisplaySingleDigit(unsigned char addr) {
    unsigned char temp=0;
    P2 = (P2 & 0x1F) | 0xE0;
    P0 = 0xFF;
    P2 = (P2 & 0x1F) | 0xC0;
    P0 = (1<<addr);
    P2 = (P2 & 0x1F) | 0xE0;
    if(segMode==2 && addr==2) temp=segTable[segData[addr]]&(~0x80);
    else if(segMode==1 && addr==6 && deviceMode==1) temp=segTable[segData[addr]]&(~0x80);
    else temp=segTable[segData[addr]];
    P0 = temp;
    P2 = (P2 & 0x1F);
}
bit selectR=1;
void ProKey() {
    static unsigned char preKey=0;
    unsigned char key=ScanKeyboard();
    if(key==0 && preKey!=0) {
        if(preKey==4) {
            if(deviceMode==0&&((int)goal.x-now.x!=0 | (int)goal.y-now.y!=0)) {
                nowX=now.x; nowY=now.y; willArrival=0; deviceMode=1;
            }
            else if(deviceMode==1) {deviceMode=2; willArrival=0;}
            else if(deviceMode==2&&distance>30) {deviceMode=1; willArrival=0;}
        }
        if(preKey==5) {
            if(deviceMode==0){now.x=now.y=0;nowX=nowY=0;}
        }
        if(preKey==8) {
            segMode++;selectR=1;
            if(segMode>=3)segMode=0;
        }
        if(preKey==9) {
            if(segMode==2) selectR = !selectR;
        }
        if(preKey==12) {
            if(segMode==2) {
                if(selectR) _R++;
                else _B+=5;
                if(_R>20) _R=20;
                if(_B>90) _B=90;
            }
        }
        if(preKey==13) {
            if(segMode==2) {
                if(selectR) _R--;
                else _B-=5;
                if(_R<10) _R=10;
                if(_B<-90) _B=-90;
            }
        }
    }
    preKey=key;
}
void PCA_Routine(void) interrupt 7 {
    static unsigned char clkCnt=0, segCnt=0;
    CCF0 = 0;
    CCAP0L = value;
    CCAP0H = value>>8;
    if(clkCnt>=100) {clkCnt=0;runFlag=1;ProKey();}
    if(segCnt>=8) segCnt=0;
    DisplaySingleDigit(segCnt);
    clkCnt++; if(clkCnt&0x01)segCnt++;
    value += 1000;
}
unsigned char uartMode=0;

/*
rtMode string
2       Idle
3       Busy
4       Wait
5       Got it
6       Error
*/
void Uart1_Isr(void) interrupt 4
{
    static unsigned x=0,y=0;static bit error=0;
    unsigned char i=0;
	if (RI)				//检测串口1接收中断
	{
        switch(uartMode) {
            case 0:
                if(SBUF=='(')uartMode=1;
                else if(SBUF=='?') {
                    switch(deviceMode) {
                        case 0:rtMode=2;break;
                        case 1:rtMode=3;break;
                        case 2:rtMode=4;break;
                    }
                }
                else if(SBUF=='#') {
                    rtMode=1;
                }
                else rtMode=6;
                break;
            case 1:
                if(SBUF>='0' && SBUF<='9') {
                    x=x*10+SBUF-'0';
                    if(x>999) error=1;
                }
                else if(SBUF==',') uartMode=2;
                else {uartMode=2;error=1;}
                break;
            case 2:
                if(SBUF>='0' && SBUF<='9') {
                    y=y*10+SBUF-'0';
                    if(y>999) error=1;
                }
                else if(SBUF==')') {
                    if(error) rtMode=6;
                    else {
                        if(deviceMode==0) {
                            goal.x=x;goal.y=y;
                            rtMode=5;
                        }
                        else rtMode=3;
                    }
                    uartMode=0;x=0;y=0;error=0;
                }
                else {
                    rtMode=6;
                    uartMode=0;x=0;y=0;error=0;
                }
                break;
            default:
                break;
        }
		RI = 0;			//清除串口1接收中断请求位
	}
}
