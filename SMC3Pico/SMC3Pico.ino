//****************************************************************************************************************
// SMC3 - Raspberry Pi Pico Port
// Basic Motor PID driver for motion simulators with up to 3 motors
// Ported from Arduino UNO to Raspberry Pi Pico
//****************************************************************************************************************

// Has input smoothing by Ron Ostafichuk on ADC inputs
#include <Arduino.h>
#include <hardware/pio.h>
#include <EEPROM.h>   // arduino-pico built-in EEPROM emulation (stored in flash)

#define EEPROM_SIZE      256
#define EEPROM_VERSION   71   // bump when the stored layout changes (71 = EEPROM struct layout)

// Set to MODE1 for use with a typical H-Bridge that requires PWM and 1 or 2 direction inputs
// Set to MODE2 for a 43A "Chinese" IBT-2 (BTS7960) H-Bridge from e-bay or equiv (NOT TESTED ON HARDWARE YET!)
//   MODE2 wiring per motor:  PWMpin -> RPWM,  ENApin -> LPWM,  ENBpin -> R_EN and L_EN tied together
#define MODE1
//#define MODE2

#if defined(MODE1) == defined(MODE2)
  #error "Define exactly one of MODE1 or MODE2"
#endif

//    COMMAND SET: MATCHES SMC3 exactly
//
//    []              		Drive all motors to defined stop positions and hold there
//    [Axx],[Bxx],[Cxx]         Send position updates for Motor 1,2,3 where xx is the binary position limitted to range 0-1024
//    [Dxx],[Exx],[Fxx]		Send the Kp parameter for motor 1,2,3 where xx is the Kp value multiplied by 100
//    [Gxx],[Hxx],[Ixx]		Send the Ki parameter for motor 1,2,3 where xx is the Ki value multiplied by 100
//    [Jxx],[Kxx],[Lxx]		Send the Kd parameter for motor 1,2,3 where xx is the Kd value multiplied by 100
//    [Mxx],[Nxx],[Oxx]		Send the Ks parameter for motor 1,2,3 where xx is the Ks value
//    [Pxy],[Qxy],[Rxy]		Send the PWMmin and PWMmax values x is the PWMmin and y is PWMmax each being in range 0-255
//    [Sxy],[Txy],[Uxy]         Send the Motor Min/Max Limits (x) and Input Min/Max Limits (y) (Note same value used for Min and Max)         
//    [Vxy],[Wxy],[Xxy]         Send the Feedback dead zone (x) and the PWM reverse duty (y) for each motor
//    [rdx]          		Read a value from the controller where x is the code for the parameter to read    
//    [ena]			Enable all motors
//    [sav]			Save parameters to non-volatile memory
//    [ver]                     Send the SMC3 software version
//



#define START_BYTE '['
#define END_BYTE ']'
#define PROCESS_PERIOD_uS 250

// DEBUG: set to 1 to print a text status line every 2 seconds (for testing in the Serial Monitor).
// MUST be set back to 0 before using the SMC3 utility or SimTools, the text will confuse them.
#define DEBUG_HEARTBEAT 0
#if DEBUG_HEARTBEAT
  // Print a checkpoint message AND blink the LED n times, so progress is visible even if USB output fails
  void DbgCheckpoint(int n, const char *msg) {
      Serial.println(msg); Serial.flush();
      for (int i = 0; i < n; i++) {
          digitalWrite(LED_BUILTIN, HIGH); delay(200);
          digitalWrite(LED_BUILTIN, LOW);  delay(200);
      }
      delay(1000);   // gap between checkpoints
  }
  #define DBG(n, msg) DbgCheckpoint(n, msg)
#else
  #define DBG(n, msg) do { } while (0)
#endif

unsigned long TimesUp = 0;

bool bLedOn = false;
int nLEDLoopCounter = 0;
int nLEDToggleValue = 8000; //2 second toggle
int nCountDownFromLastCom = 0; // 8 seconds after last coms, drop the toggle rate to 1 per second

int Feedback1 = 512;
int Feedback2 = 512;
int Feedback3 = 512;
int Target1 = 512;
int Target2 = 512;
int Target3 = 512;

// Feedback smoothing accumulators: position x16 (fixed point) so the 90/10 average
// does not lose fractions to integer truncation. Start at 512, matching Feedback1..3.
#define FEEDBACK_FRAC_BITS 4
int32_t FeedbackAcc1 = 512 << FEEDBACK_FRAC_BITS;
int32_t FeedbackAcc2 = 512 << FEEDBACK_FRAC_BITS;
int32_t FeedbackAcc3 = 512 << FEEDBACK_FRAC_BITS;

// 90/10 running average of an ADC reading; returns the smoothed position rounded to the nearest count
int SmoothFeedback(int32_t &Acc, int Reading) {
    Acc += (((int32_t)Reading << FEEDBACK_FRAC_BITS) - Acc) / 10;
    return (int)((Acc + (1 << (FEEDBACK_FRAC_BITS - 1))) >> FEEDBACK_FRAC_BITS);
}

int BufferEnd = -1;
unsigned int RxBuffer[5] = {0};
unsigned long LoopCount = 0;
unsigned long LastCount = 0;
byte errorcount = 0;
unsigned long RxByteCount = 0;       // debug: total bytes received
unsigned long CmdCount = 0;          // debug: total valid commands parsed
unsigned long HeartbeatCounter = 0;  // debug: counts 250us loops between status lines
unsigned int CommsTimeout = 0;
byte PowerScale = 7;

// Pico GPIO Pin Assignments (adjust these to your wiring)
const int PWMpin1 = 0;      // Motor 1 PWM (GP0)
const int PWMpin2 = 1;      // Motor 2 PWM (GP1)
const int PWMpin3 = 2;      // Motor 3 PWM (GP2)
const int ENApin1 = 3;      // Motor 1 H-Bridge ENA (GP3)
const int ENBpin1 = 4;      // Motor 1 H-Bridge ENB (GP4)
const int ENApin2 = 5;      // Motor 2 H-Bridge ENA (GP5)
const int ENBpin2 = 6;      // Motor 2 H-Bridge ENB (GP6)
const int ENApin3 = 7;      // Motor 3 H-Bridge ENA (GP7)
const int ENBpin3 = 8;      // Motor 3 H-Bridge ENB (GP8)
const int FeedbackPin1 = A0; //26;  // Motor 1 feedback ADC0 (GP26/A0)
const int FeedbackPin2 = A1; //27;  // Motor 2 feedback ADC1 (GP27/A1)
const int FeedbackPin3 = A2; //28;  // Motor 3 feedback ADC2 (GP28/A2)

int DeadZone1 = 0;
int DeadZone2 = 0;
int DeadZone3 = 0;

int CutoffLimitMax1 = 1000;
int CutoffLimitMax2 = 1000;
int CutoffLimitMax3 = 1000;
int CutoffLimitMin1 = 0;
int CutoffLimitMin2 = 0;
int CutoffLimitMin3 = 0;

int InputClipMax1 = 970;
int InputClipMax2 = 970;
int InputClipMax3 = 970;
int InputClipMin1 = 30;
int InputClipMin2 = 30;
int InputClipMin3 = 30;

int PIDProcessDivider = 1;
int PIDProcessCounter = 0;
int SerialFeedbackCounter = 0;
int SerialFeedbackEnabled = 0;

int Ks1 = 1;
long Kp1_x100 = 0;
long Ki1_x100 = 0;
long Kd1_x100 = 0;
int Ks2 = 1;
long Kp2_x100 = 0;
long Ki2_x100 = 0;
long Kd2_x100 = 0;
int Ks3 = 1;
long Kp3_x100 = 0;
long Ki3_x100 = 0;
long Kd3_x100 = 0;

int PWMout1 = 0;
int PWMout2 = 0;
int PWMout3 = 0;

int Disable1 = 1;
int Disable2 = 1;
int Disable3 = 1;

int PWMoffset1 = 0;
int PWMoffset2 = 0;
int PWMoffset3 = 0;
int PWMmax1 = 245;
int PWMmax2 = 245;
int PWMmax3 = 245;
int PWMrev1 = 0;
int PWMrev2 = 0;
int PWMrev3 = 0;

#define PWM_FREQ_KHZ_DEFAULT 20
#define PWM_FREQ_KHZ_MIN     1
#define PWM_FREQ_KHZ_MAX     100
unsigned int PWMFreqKHz = PWM_FREQ_KHZ_DEFAULT;  // PWM frequency in kHz, set by the host with [~x] and saved to EEPROM

//****************************************************************************************************************
// Function Prototypes
//****************************************************************************************************************
void DisableMotor1();
void DisableMotor2();
void DisableMotor3();
void EnableMotor1();
void EnableMotor2();
void EnableMotor3();
void WriteEEProm();
void ReadEEProm();
void LoadDefaults();
void SetPWMFreqKHz(int kHz);

//****************************************************************************************************************
// Non-volatile Storage Functions (EEPROM emulation in flash)
//****************************************************************************************************************

struct StoredSettings {
    uint8_t  version;
    uint16_t cutMin1, inpMin1, deadZ1;
    uint16_t cutMin2, inpMin2, deadZ2;
    uint16_t cutMin3, inpMin3, deadZ3;
    int32_t  kp1, ki1, kd1;
    int32_t  kp2, ki2, kd2;
    int32_t  kp3, ki3, kd3;
    int16_t  ks1, ks2, ks3;
    uint8_t  pwmOff1, pwmOff2, pwmOff3;
    uint8_t  pwmMax1, pwmMax2, pwmMax3;
    uint8_t  pwmRev1, pwmRev2, pwmRev3;
    uint8_t  pidDiv;
    uint16_t pwmFreqKHz;
};

// Load the factory default settings into the working variables (used on first boot)
void LoadDefaults() {
    CutoffLimitMin1 = 23;  InputClipMin1 = 100;  DeadZone1 = 0;
    CutoffLimitMin2 = 23;  InputClipMin2 = 100;  DeadZone2 = 0;
    CutoffLimitMin3 = 23;  InputClipMin3 = 100;  DeadZone3 = 0;
    CutoffLimitMax1 = 1023 - CutoffLimitMin1;  InputClipMax1 = 1023 - InputClipMin1;
    CutoffLimitMax2 = 1023 - CutoffLimitMin2;  InputClipMax2 = 1023 - InputClipMin2;
    CutoffLimitMax3 = 1023 - CutoffLimitMin3;  InputClipMax3 = 1023 - InputClipMin3;

    Kp1_x100 = 100;  Ki1_x100 = 40;  Kd1_x100 = 40;
    Kp2_x100 = 420;  Ki2_x100 = 40;  Kd2_x100 = 40;
    Kp3_x100 = 420;  Ki3_x100 = 40;  Kd3_x100 = 40;
    Ks1 = 1;  Ks2 = 1;  Ks3 = 1;

    PWMoffset1 = 50;  PWMoffset2 = 50;  PWMoffset3 = 50;
    PWMmax1 = 100;    PWMmax2 = 100;    PWMmax3 = 100;
    PWMrev1 = 200;    PWMrev2 = 200;    PWMrev3 = 200;

    PIDProcessDivider = 1;
    PWMFreqKHz = PWM_FREQ_KHZ_DEFAULT;
}

// Set the PWM frequency (kHz) and apply it; takes effect on the next analogWrite of each pin
void SetPWMFreqKHz(int kHz) {
    if (kHz < PWM_FREQ_KHZ_MIN || kHz > PWM_FREQ_KHZ_MAX) return;   // ignore out of range requests
    PWMFreqKHz = kHz;
    analogWriteFreq(PWMFreqKHz * 1000UL);
}

void WriteEEProm() {
    StoredSettings s;
    s.version = EEPROM_VERSION;
    s.cutMin1 = CutoffLimitMin1;  s.inpMin1 = InputClipMin1;  s.deadZ1 = DeadZone1;
    s.cutMin2 = CutoffLimitMin2;  s.inpMin2 = InputClipMin2;  s.deadZ2 = DeadZone2;
    s.cutMin3 = CutoffLimitMin3;  s.inpMin3 = InputClipMin3;  s.deadZ3 = DeadZone3;
    s.kp1 = Kp1_x100;  s.ki1 = Ki1_x100;  s.kd1 = Kd1_x100;
    s.kp2 = Kp2_x100;  s.ki2 = Ki2_x100;  s.kd2 = Kd2_x100;
    s.kp3 = Kp3_x100;  s.ki3 = Ki3_x100;  s.kd3 = Kd3_x100;
    s.ks1 = Ks1;  s.ks2 = Ks2;  s.ks3 = Ks3;
    s.pwmOff1 = PWMoffset1;  s.pwmOff2 = PWMoffset2;  s.pwmOff3 = PWMoffset3;
    s.pwmMax1 = PWMmax1;     s.pwmMax2 = PWMmax2;     s.pwmMax3 = PWMmax3;
    s.pwmRev1 = PWMrev1;     s.pwmRev2 = PWMrev2;     s.pwmRev3 = PWMrev3;
    s.pidDiv = constrain(PIDProcessDivider, 1, 10);
    s.pwmFreqKHz = PWMFreqKHz;

    EEPROM.put(0, s);
    EEPROM.commit();   // actually writes the buffer to flash
}

void ReadEEProm() {
    StoredSettings s;
    EEPROM.get(0, s);

    if (s.version != EEPROM_VERSION) {   // nothing valid saved yet (or old layout)
        LoadDefaults();
        WriteEEProm();
        return;
    }

    CutoffLimitMin1 = s.cutMin1;  InputClipMin1 = s.inpMin1;  DeadZone1 = s.deadZ1;
    CutoffLimitMin2 = s.cutMin2;  InputClipMin2 = s.inpMin2;  DeadZone2 = s.deadZ2;
    CutoffLimitMin3 = s.cutMin3;  InputClipMin3 = s.inpMin3;  DeadZone3 = s.deadZ3;
    CutoffLimitMax1 = 1023 - CutoffLimitMin1;  InputClipMax1 = 1023 - InputClipMin1;
    CutoffLimitMax2 = 1023 - CutoffLimitMin2;  InputClipMax2 = 1023 - InputClipMin2;
    CutoffLimitMax3 = 1023 - CutoffLimitMin3;  InputClipMax3 = 1023 - InputClipMin3;

    Kp1_x100 = s.kp1;  Ki1_x100 = s.ki1;  Kd1_x100 = s.kd1;
    Kp2_x100 = s.kp2;  Ki2_x100 = s.ki2;  Kd2_x100 = s.kd2;
    Kp3_x100 = s.kp3;  Ki3_x100 = s.ki3;  Kd3_x100 = s.kd3;
    Ks1 = s.ks1;  Ks2 = s.ks2;  Ks3 = s.ks3;

    PWMoffset1 = s.pwmOff1;  PWMoffset2 = s.pwmOff2;  PWMoffset3 = s.pwmOff3;
    PWMmax1 = s.pwmMax1;     PWMmax2 = s.pwmMax2;     PWMmax3 = s.pwmMax3;
    PWMrev1 = s.pwmRev1;     PWMrev2 = s.pwmRev2;     PWMrev3 = s.pwmRev3;

    PIDProcessDivider = constrain(s.pidDiv, 1, 10);
    if (s.pwmFreqKHz >= PWM_FREQ_KHZ_MIN && s.pwmFreqKHz <= PWM_FREQ_KHZ_MAX) {
        PWMFreqKHz = s.pwmFreqKHz;
    } else {
        PWMFreqKHz = PWM_FREQ_KHZ_DEFAULT;
    }
}

//****************************************************************************************************************
// Serial Communication Functions
//****************************************************************************************************************
void SendTwoValues(int id, int v1, int v2) {
    Serial.write(START_BYTE);
    Serial.write(id);
    Serial.write(v1);
    Serial.write(v2);
    Serial.write(END_BYTE);
}

void SendValue(int id, int value) {
    int low, high;
    high = value / 256;
    low = value - (high * 256);
    
    Serial.write(START_BYTE);
    Serial.write(id);
    Serial.write(high);
    Serial.write(low);
    Serial.write(END_BYTE);
}

int DeltaLoopCount() {
    unsigned long Delta;
    
    if ((LastCount == 0) || ((LoopCount - LastCount) > 32000)) {
        Delta = 0;
        LastCount = LoopCount;
    } else {
        Delta = LoopCount - LastCount;
        LastCount = LoopCount;
    }
    return (int)Delta;
}

//****************************************************************************************************************
// Command Parser
//****************************************************************************************************************
void ParseCommand() {
    CommsTimeout = 0;    // reset the comms timeout counter to indicate we are getting packets
    CmdCount++;
    
    switch (RxBuffer[0]) 
    {
        case 'A':
            Target1=(RxBuffer[1]*256)+RxBuffer[2];
            if (Target1>InputClipMax1) { Target1=InputClipMax1; }
            else if (Target1<InputClipMin1) { Target1=InputClipMin1; }
            break;
        case 'B':
            Target2=(RxBuffer[1]*256)+RxBuffer[2];
            if (Target2>InputClipMax2) { Target2=InputClipMax2; }
            else if (Target2<InputClipMin2) { Target2=InputClipMin2; }
            break;
        case 'C':
            Target3=(RxBuffer[1]*256)+RxBuffer[2];
            if (Target3>InputClipMax3) { Target3=InputClipMax3; }
            else if (Target3<InputClipMin3) { Target3=InputClipMin3; }
            break;
        case 'r':
            if (RxBuffer[1]=='d')      // rd - Read a value from the ArduinoPID - next byte identifies value to read
            {
                switch (RxBuffer[2]) 
                {
                    case 'A':
                        SendTwoValues('A',Feedback1/4,Target1/4);
                        break;
                    case 'B':
                        SendTwoValues('B',Feedback2/4,Target2/4);
                        break;
                    case 'C':
                        SendTwoValues('C',Feedback3/4,Target3/4);
                        break;
                    case 'a':
                        SendTwoValues('a',PIDProcessDivider*16 + Disable1+(Disable2*2)+(Disable3*4),constrain(PWMout1,0,255));
                        break;
                    case 'b':
                        SendTwoValues('b',PIDProcessDivider*16 + Disable1+(Disable2*2)+(Disable3*4),constrain(PWMout2,0,255));
                        break;
                    case 'c':
                        SendTwoValues('c',PIDProcessDivider*16 + Disable1+(Disable2*2)+(Disable3*4),constrain(PWMout3,0,255));
                        break;
                    case 'D':
                        SendValue('D',Kp1_x100);
                        break;
                    case 'E':
                        SendValue('E',Kp2_x100);
                        break;
                    case 'F':
                        SendValue('F',Kp3_x100);
                        break;
                    case 'G':
                        SendValue('G',Ki1_x100);
                        break;
                    case 'H':
                        SendValue('H',Ki2_x100);
                        break;
                    case 'I':
                        SendValue('I',Ki3_x100);
                        break;
                    case 'J':
                        SendValue('J',Kd1_x100);
                        break;
                    case 'K':
                        SendValue('K',Kd2_x100);
                        break;
                    case 'L':
                        SendValue('L',Kd3_x100);
                        break;
                    case 'M':
                        SendValue('M',Ks1);
                        break;
                    case 'N':
                        SendValue('N',Ks2);
                        break;
                    case 'O':
                        SendValue('O',Ks3);
                        break;
                    case 'P':
                        SendTwoValues('P',PWMoffset1,PWMmax1);
                        break;
                    case 'Q':
                        SendTwoValues('Q',PWMoffset2,PWMmax2);
                        break;
                    case 'R':
                        SendTwoValues('R',PWMoffset3,PWMmax3);
                        break;
                    case 'S':
                        SendTwoValues('S',CutoffLimitMin1,InputClipMin1);
                        break;
                    case 'T':
                        SendTwoValues('T',CutoffLimitMin2,InputClipMin2);
                        break;
                    case 'U':
                        SendTwoValues('U',CutoffLimitMin3,InputClipMin3);
                        break;
                    case 'V':
                        SendTwoValues('V',DeadZone1,PWMrev1);
                        break;
                    case 'W':
                        SendTwoValues('W',DeadZone2,PWMrev2);
                        break;
                    case 'X':
                        SendTwoValues('X',DeadZone3,PWMrev3);
                        break;
                    case 'Y':
                        SendTwoValues('Y',PIDProcessDivider*16 + Disable1+(Disable2*2)+(Disable3*4),0);  // Second byte not yet used
                        break;
                    case 'Z':
                        SendValue('Z',DeltaLoopCount());
                        break;
                    case '~':
                        SendTwoValues('~',PWMFreqKHz,PWMFreqKHz);  // PWM frequency in kHz (same units as the [~x] set command)
                        break;
                     case '?':
                        break;
                }
            }
            break;
        case 'D':
            Kp1_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'E':
            Kp2_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'F':
            Kp3_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'G':
            Ki1_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'H':
            Ki2_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'I':
            Ki3_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'J':
            Kd1_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'K':
            Kd2_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'L':
            Kd3_x100=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'M':
            Ks1=(RxBuffer[1]*256)+RxBuffer[2];       
            break;
        case 'N':
            Ks2=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'O':
            Ks3=(RxBuffer[1]*256)+RxBuffer[2];
            break;
        case 'P':
            PWMoffset1=RxBuffer[1];
            PWMmax1=RxBuffer[2];
            break;
        case 'Q':
            PWMoffset2=RxBuffer[1];
            PWMmax2=RxBuffer[2];
            break;
        case 'R':
            PWMoffset3=RxBuffer[1];
            PWMmax3=RxBuffer[2];
            break;
        case 'S':
            CutoffLimitMin1=RxBuffer[1];
            CutoffLimitMax1=1023-CutoffLimitMin1;
            InputClipMin1=RxBuffer[2];
            InputClipMax1=1023-InputClipMin1;
            break;
        case 'T':
            CutoffLimitMin2=RxBuffer[1];
            CutoffLimitMax2=1023-CutoffLimitMin2;
            InputClipMin2=RxBuffer[2];
            InputClipMax2=1023-InputClipMin2;
            break;
        case 'U':
            CutoffLimitMin3=RxBuffer[1];
            CutoffLimitMax3=1023-CutoffLimitMin3;
            InputClipMin3=RxBuffer[2];
            InputClipMax3=1023-InputClipMin3;
            break;
        case 'V':
            DeadZone1=RxBuffer[1];
            PWMrev1=RxBuffer[2];
            break;
        case 'W':
            DeadZone2=RxBuffer[1];
            PWMrev2=RxBuffer[2];
            break;
        case 'X':
            DeadZone3=RxBuffer[1];
            PWMrev3=RxBuffer[2];
            break;
        case 'Z':
            PIDProcessDivider=constrain(RxBuffer[1],1,10);
            // ???=RxBuffer[2];   // second byte not yet used
            break;
        case '~':
            SetPWMFreqKHz(RxBuffer[1]);   // PWM frequency in kHz (1-100); out of range values are ignored
            break;
        case 'm':
            if (RxBuffer[1]=='o' && RxBuffer[2]=='1')   // Monitor motor 1 (auto sends position and feedback data to host
            {
                SerialFeedbackEnabled= 1;   // Motor 1
            }
            if (RxBuffer[1]=='o' && RxBuffer[2]=='2')   // Monitor motor 2 (auto sends position and feedback data to host
            {
                SerialFeedbackEnabled= 2;   // Motor 2
            }
            if (RxBuffer[1]=='o' && RxBuffer[2]=='3')   // Monitor motor 3 (auto sends position and feedback data to host
            {
                SerialFeedbackEnabled= 3;   // Motor 3
            }
            if (RxBuffer[1]=='o' && RxBuffer[2]=='0')   // Switch off auto monitoring data feedback
            {
                SerialFeedbackEnabled= 0;
            }
            break;
        case 's':
            if (RxBuffer[1]=='a' && RxBuffer[2]=='v')   // Save all settings to EEPROM
            {
                WriteEEProm();
            }
            break;
        case 'v':
            if (RxBuffer[1]=='e' && RxBuffer[2]=='r')   // Send back the SMC3 software version
            {
                SendValue('v',70);     // Software Version - divide by 100 to get version - ie 101= ver1.01  MATCH LAST SMC3 version NUMBER
            }
            break;
        case 'e':
            if (RxBuffer[1]=='n' && RxBuffer[2]=='a')   // Enable all motors
            {
                EnableMotor1();
                EnableMotor2();
                EnableMotor3();
            }
            else if (RxBuffer[1]=='n' && RxBuffer[2]=='1')   // Enable motor 1
            {
                EnableMotor1();
            }
            else if (RxBuffer[1]=='n' && RxBuffer[2]=='2')   // Enable motor 2
            {
                EnableMotor2();
            }
            else if (RxBuffer[1]=='n' && RxBuffer[2]=='3')   // Enable motor 3
            {
                EnableMotor3();
            }
            break;
        case '?':
            break;
//        default: 
    }  
  
}

void CheckForSerial() {
    while (Serial.available()) {
        if( nCountDownFromLastCom < 8*4000)
            nCountDownFromLastCom = 8*4000; // restart 8 second timeout for faster flashing of led
        unsigned int RxByte = 0;
        RxByteCount++;
        if (BufferEnd == -1) {
            RxByte = Serial.read();
            if (RxByte != START_BYTE) {
                BufferEnd = -1;
                errorcount++;
            } else {
                BufferEnd = 0;
            }
        } else {
            RxByte = Serial.read();
            RxBuffer[BufferEnd] = RxByte;
            BufferEnd++;
            if (BufferEnd > 3) {
                if (RxBuffer[3] == END_BYTE ) {
                    nLEDToggleValue = 1000; // fast flash when getting commands
                    ParseCommand();
                } else {
                    errorcount++;
                    nLEDToggleValue = 10; // super fast flash on error
                }
                BufferEnd = -1;
            }
        }
    }
}

//****************************************************************************************************************
// Motor Control Functions
//****************************************************************************************************************

// Drive one H-Bridge.  Dir: +1 = forward, -1 = reverse, 0 = stop.  Duty is the PWM duty 0-255.
// MODE1: PWMpin = PWM, ENApin/ENBpin = direction inputs (forward = ENA high, reverse = ENB high)
// MODE2: PWMpin = RPWM, ENApin = LPWM (both PWM), ENBpin = R_EN/L_EN (handled by Enable/DisableMotorN)
void DriveBridge(int PWMpin, int ENApin, int ENBpin, int Dir, int Duty) {
#ifdef MODE1
    digitalWrite(ENApin, (Dir > 0) ? HIGH : LOW);
    digitalWrite(ENBpin, (Dir < 0) ? HIGH : LOW);
    analogWrite(PWMpin, (Dir == 0) ? 0 : Duty);
#endif
#ifdef MODE2
    (void)ENBpin;
    if (Dir > 0) {
        analogWrite(ENApin, 0);       // switch off the other side first so both never drive at once
        analogWrite(PWMpin, Duty);
    } else if (Dir < 0) {
        analogWrite(PWMpin, 0);
        analogWrite(ENApin, Duty);
    } else {
        analogWrite(PWMpin, 0);
        analogWrite(ENApin, 0);
    }
#endif
}

// Shared output logic for one motor: PWM reverse at the input clip limits, dead zone, PWM offset and max
void SetOutputsMotor(int PWMpin, int ENApin, int ENBpin, int Feedback, int Target, int &PWMout,
                     int InputClipMin, int InputClipMax, int DeadZone,
                     int PWMoffset, int PWMmax, int PWMrev) {
    if ((Feedback > InputClipMax) && (PWMrev != 0)) {
        PWMout = PWMrev;
        DriveBridge(PWMpin, ENApin, ENBpin, -1, PWMrev);
    } else if ((Feedback < InputClipMin) && (PWMrev != 0)) {
        PWMout = PWMrev;
        DriveBridge(PWMpin, ENApin, ENBpin, +1, PWMrev);
    } else if ((Target > (Feedback + DeadZone)) || (Target < (Feedback - DeadZone))) {
        int Dir = (PWMout >= 0) ? +1 : -1;
        PWMout = abs(PWMout) + PWMoffset;
        if (PWMout > PWMmax) PWMout = PWMmax;
        DriveBridge(PWMpin, ENApin, ENBpin, Dir, PWMout);
    } else {
        PWMout = PWMoffset;
        DriveBridge(PWMpin, ENApin, ENBpin, 0, 0);
    }
}

void SetOutputsMotor1() {
    SetOutputsMotor(PWMpin1, ENApin1, ENBpin1, Feedback1, Target1, PWMout1,
                    InputClipMin1, InputClipMax1, DeadZone1, PWMoffset1, PWMmax1, PWMrev1);
}

void SetOutputsMotor2() {
    SetOutputsMotor(PWMpin2, ENApin2, ENBpin2, Feedback2, Target2, PWMout2,
                    InputClipMin2, InputClipMax2, DeadZone2, PWMoffset2, PWMmax2, PWMrev2);
}

void SetOutputsMotor3() {
    SetOutputsMotor(PWMpin3, ENApin3, ENBpin3, Feedback3, Target3, PWMout3,
                    InputClipMin3, InputClipMax3, DeadZone3, PWMoffset3, PWMmax3, PWMrev3);
}

//****************************************************************************************************************
// PID Calculation Functions
//****************************************************************************************************************
int CalcMotor1PID(int TargetPosition, int CurrentPosition) {
    static int Error = 0;
    static long pTerm_x100 = 0;
    static long dTerm_x100 = 0;
    static long iTerm_x100 = 0;
    static int CumError = 0;
    static int LastPosition = 0;
    static int DeltaPosition = 0;
    static int KdFilterCount = 0;
    
    Error = TargetPosition - CurrentPosition;
    if (abs(Error) <= DeadZone1) {
        CumError = 0;
    } else {
        CumError += Error;
        CumError = constrain(CumError, -1024, 1024);
    }
    
    pTerm_x100 = Kp1_x100 * (long)Error;
    iTerm_x100 = (Ki1_x100 * (long)CumError);
    
    KdFilterCount++;
    if (KdFilterCount >= Ks1) {
        DeltaPosition = (CurrentPosition - LastPosition);
        LastPosition = CurrentPosition;
        dTerm_x100 = (Kd1_x100 * (long)DeltaPosition);
        KdFilterCount = 0;
    }
    
    return constrain((pTerm_x100 + iTerm_x100 - dTerm_x100) >> PowerScale, -255, 255);
}

int CalcMotor2PID(int TargetPosition, int CurrentPosition) {
    static int Error = 0;
    static long pTerm_x100 = 0;
    static long dTerm_x100 = 0;
    static long iTerm_x100 = 0;
    static int CumError = 0;
    static int LastPosition = 0;
    static int DeltaPosition = 0;
    static int KdFilterCount = 0;
    
    Error = TargetPosition - CurrentPosition;
    if (abs(Error) <= DeadZone2) {
        CumError = 0;
    } else {
        CumError += Error;
        CumError = constrain(CumError, -1024, 1024);
    }
    
    pTerm_x100 = Kp2_x100 * (long)Error;
    iTerm_x100 = (Ki2_x100 * (long)CumError);
    
    KdFilterCount++;
    if (KdFilterCount >= Ks2) {
        DeltaPosition = (CurrentPosition - LastPosition);
        LastPosition = CurrentPosition;
        dTerm_x100 = (Kd2_x100 * (long)DeltaPosition);
        KdFilterCount = 0;
    }
    
    return constrain((pTerm_x100 + iTerm_x100 - dTerm_x100) >> PowerScale, -255, 255);
}

int CalcMotor3PID(int TargetPosition, int CurrentPosition) {
    static int Error = 0;
    static long pTerm_x100 = 0;
    static long dTerm_x100 = 0;
    static long iTerm_x100 = 0;
    static int CumError = 0;
    static int LastPosition = 0;
    static int DeltaPosition = 0;
    static int KdFilterCount = 0;
    
    Error = TargetPosition - CurrentPosition;
    if (abs(Error) <= DeadZone3) {
        CumError = 0;
    } else {
        CumError += Error;
        CumError = constrain(CumError, -1024, 1024);
    }
    
    pTerm_x100 = Kp3_x100 * (long)Error;
    iTerm_x100 = (Ki3_x100 * (long)CumError);

    KdFilterCount++;
    if (KdFilterCount >= Ks3) {
        DeltaPosition = (CurrentPosition - LastPosition);
        LastPosition = CurrentPosition;
        dTerm_x100 = (Kd3_x100 * (long)DeltaPosition);
        KdFilterCount = 0;
    }
    
    return constrain((pTerm_x100 + iTerm_x100 - dTerm_x100) >> PowerScale, -255, 255);
}

//****************************************************************************************************************
// Motor Enable / Disable Functions
//****************************************************************************************************************
void DisableMotor(int PWMpin, int ENApin, int ENBpin) {
    DriveBridge(PWMpin, ENApin, ENBpin, 0, 0);   // no drive
#ifdef MODE2
    digitalWrite(ENBpin, LOW);                   // IBT-2: R_EN/L_EN low = bridge off
#endif
}

void EnableMotor(int ENBpin) {
#ifdef MODE2
    // IBT-2: pulse R_EN/L_EN low to clear any latched over-temperature / over-current fault, then leave high
    digitalWrite(ENBpin, LOW);
    delayMicroseconds(10);
    digitalWrite(ENBpin, HIGH);
#else
    (void)ENBpin;
#endif
}

void DisableMotor1() { Disable1 = 1; DisableMotor(PWMpin1, ENApin1, ENBpin1); }
void DisableMotor2() { Disable2 = 1; DisableMotor(PWMpin2, ENApin2, ENBpin2); }
void DisableMotor3() { Disable3 = 1; DisableMotor(PWMpin3, ENApin3, ENBpin3); }

void EnableMotor1() { Disable1 = 0; EnableMotor(ENBpin1); }
void EnableMotor2() { Disable2 = 0; EnableMotor(ENBpin2); }
void EnableMotor3() { Disable3 = 0; EnableMotor(ENBpin3); }

//****************************************************************************************************************
// Setup
//****************************************************************************************************************
void setup() {
    Serial.begin(115200);          // baud rate is ignored for USB CDC, any rate works on the PC side
    //Serial.ignoreFlowControl(true); // send replies even if the PC software does not raise DTR
#if DEBUG_HEARTBEAT
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);   // LED solid ON = setup() has started, waiting for Serial Monitor
    // Wait up to 10 seconds for the Serial Monitor to open so the startup messages are not lost
    unsigned long tWait = millis();
    while (!Serial && (millis() - tWait) < 10000) { delay(10); }
    digitalWrite(LED_BUILTIN, LOW);
    delay(1000);
    DBG(1, "DBG 1: setup started, USB serial OK");
#endif

    //turn on light to show program start
    // LED_BUILTIN works on both the Pico (GP25) and the Pico W (LED on the wireless chip)
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

    delay(1000);

    digitalWrite(LED_BUILTIN, LOW);
    DBG(2, "DBG 2: LED OK");

    // Start the EEPROM emulation (reserves a flash sector for settings)
    EEPROM.begin(EEPROM_SIZE);
    DBG(3, "DBG 3: EEPROM.begin OK");
    
    // Configure PWM pins
    pinMode(PWMpin1, OUTPUT);
    pinMode(PWMpin2, OUTPUT);
    pinMode(PWMpin3, OUTPUT);
    
    // Configure direction pins (MODE2: ENApin is the LPWM output, ENBpin is the bridge enable)
    pinMode(ENApin1, OUTPUT);
    pinMode(ENBpin1, OUTPUT);
    pinMode(ENApin2, OUTPUT);
    pinMode(ENBpin2, OUTPUT);
    pinMode(ENApin3, OUTPUT);
    pinMode(ENBpin3, OUTPUT);
    
    // Configure ADC pins
    pinMode(FeedbackPin1, INPUT);
    pinMode(FeedbackPin2, INPUT);
    pinMode(FeedbackPin3, INPUT);
    
    // Set PWM frequency (default until the stored setting is read below)
    analogWriteFreq(PWMFreqKHz * 1000UL);
    analogWriteRange(255);  // 8-bit resolution for PWM output
    
    // Set ADC resolution to 10-bit (0-1023) to match Arduino
    analogReadResolution(10);
    DBG(4, "DBG 4: pins, PWM and ADC setup OK");
    
    // Initialize motors to stopped state
    DisableMotor1();
    DisableMotor2();
    DisableMotor3();
    DBG(5, "DBG 5: motors disabled OK");
    
    // Read stored parameters
    ReadEEProm();
    SetPWMFreqKHz(PWMFreqKHz);   // apply the stored PWM frequency
    DBG(6, "DBG 6: ReadEEProm OK");
    
    // Enable motors
    EnableMotor1();
    EnableMotor2();
    EnableMotor3();

    // Initialize timing
    TimesUp = micros();
    PIDProcessCounter = 0;
    DBG(7, "DBG 7: setup finished, entering loop");
}

//****************************************************************************************************************
// Main Loop, gets called repeatedly forever...
//****************************************************************************************************************
void loop() {
#if DEBUG_HEARTBEAT
    static bool bFirstLoop = true;
    if (bFirstLoop) { bFirstLoop = false; DBG(8, "DBG 8: first loop running"); }
#endif


    // Main Program loop
    // Wait for next PID update cycle
    while ((micros() - TimesUp) < PROCESS_PERIOD_uS) {
        // Check serial during wait
        if (Serial.available()) {
            CheckForSerial();
        }
    }
    TimesUp += PROCESS_PERIOD_uS;
    
    PIDProcessCounter++;

    
    if( --nCountDownFromLastCom < 0)
    {
        nCountDownFromLastCom = 0;
        nLEDToggleValue = 4000; // return to 1 per second toggle
    }

    // flash LED to show program is running
    if( ++nLEDLoopCounter % nLEDToggleValue == 0)
    {
        bLedOn = !bLedOn;
        digitalWrite(LED_BUILTIN, bLedOn ? HIGH : LOW); // toggles once every second on startup , once every half second on comms working
    }

    if (PIDProcessCounter >= PIDProcessDivider) {
        PIDProcessCounter = 0;
        
        // Update Motor 1
        int Pin1Reading = analogRead(FeedbackPin1);
        Feedback1 = SmoothFeedback(FeedbackAcc1, Pin1Reading); // input smoothing by Ron
        
        if ((Feedback1 > CutoffLimitMax1) || (Feedback1 < CutoffLimitMin1)) {
            DisableMotor1();
        }
        PWMout1 = CalcMotor1PID(Target1, Feedback1);
        if (Disable1 == 0) {
            SetOutputsMotor1();
        } else {
            PWMout1 = 0;
        }
        
        // Update Motor 2
        int Pin2Reading = analogRead(FeedbackPin2);
        Feedback2 = SmoothFeedback(FeedbackAcc2, Pin2Reading); // input smoothing by Ron
        
        if ((Feedback2 > CutoffLimitMax2) || (Feedback2 < CutoffLimitMin2)) {
            DisableMotor2();
        }
        PWMout2 = CalcMotor2PID(Target2, Feedback2);
        if (Disable2 == 0) {
            SetOutputsMotor2();
        } else {
            PWMout2 = 0;
        }
        
        // Update Motor 3
        int Pin3Reading = analogRead(FeedbackPin3);
        Feedback3 = SmoothFeedback(FeedbackAcc3, Pin3Reading); // input smoothing by Ron

        if ((Feedback3 > CutoffLimitMax3) || (Feedback3 < CutoffLimitMin3)) {
            DisableMotor3();
        }
        PWMout3 = CalcMotor3PID(Target3, Feedback3);
        if (Disable3 == 0) {
            SetOutputsMotor3();
        } else {
            PWMout3 = 0;
        }
        
        LoopCount++;
    }
    
    CheckForSerial();
    
#if DEBUG_HEARTBEAT
    // Print a status line every 2 seconds (8000 loops x 250us)
    if (++HeartbeatCounter >= 8000) {
        HeartbeatCounter = 0;
        Serial.print("SMC3Pico alive t=");   Serial.print(millis());
        Serial.print("ms rxBytes=");         Serial.print(RxByteCount);
        Serial.print(" cmds=");              Serial.print(CmdCount);
        Serial.print(" errors=");            Serial.print(errorcount);
        Serial.print(" fb1=");               Serial.print(Feedback1);
        Serial.print(" fb2=");               Serial.print(Feedback2);
        Serial.print(" fb3=");               Serial.println(Feedback3);
    }
#endif

    // Send feedback if monitoring is enabled
    SerialFeedbackCounter++;
    if (SerialFeedbackCounter >= 80) {
        if (SerialFeedbackEnabled == 1) {
            SendTwoValues('A', Feedback1 / 4, Target1 / 4);
            SendTwoValues('a', PIDProcessDivider * 16 + Disable1 + (Disable2 * 2) + (Disable3 * 4), 
                        constrain(PWMout1, 0, 255));
        } else if (SerialFeedbackEnabled == 2) {
            SendTwoValues('B', Feedback2 / 4, Target2 / 4);
            SendTwoValues('b', PIDProcessDivider * 16 + Disable1 + (Disable2 * 2) + (Disable3 * 4), 
                        constrain(PWMout2, 0, 255));
        } else if (SerialFeedbackEnabled == 3) {
            SendTwoValues('C', Feedback3 / 4, Target3 / 4);
            SendTwoValues('c', PIDProcessDivider * 16 + Disable1 + (Disable2 * 2) + (Disable3 * 4), 
                        constrain(PWMout3, 0, 255));
        }
        SerialFeedbackCounter = 0;        
    }
    
    // Communications timeout handling
    CommsTimeout++;
    if (CommsTimeout >= 60000) {
        CommsTimeout = 60000;
        PowerScale = 9;
    } else {
        PowerScale = 7;
    }

}