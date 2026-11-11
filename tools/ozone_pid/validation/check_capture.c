/* Host test of the actual recorder with MCU/CAN substitutes. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define DJI_MOTOR_H
#define ROBOT_DEF_H
#define DJI_CAPTURE_STORAGE
#define DART_PID_CAPTURE_CAPACITY 8000u
#define DART_PID_CAPTURE_DEFAULT_BUS 1u
#define DART_PID_CAPTURE_DEFAULT_MOTOR_ID 1u
#define M3508 1
#define MOTOR_ENABLED 1
static int hcan1, hcan2;
static uint32_t SystemCoreClock=168000000u;
static struct { uint32_t CYCCNT; } dwt;
#define DWT (&dwt)
static uint32_t tick;
static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t p) { (void)p; }
static void __DMB(void) {}
typedef struct { void *can_handle; uint32_t tx_id; } FakeCAN;
typedef struct {
    int motor_type;
    FakeCAN *motor_can_instance;
    struct { float speed_aps; } measure;
    struct { struct { uint32_t Improve; float Kp,Ki,Kd; } speed_PID; } motor_controller;
    struct { uint32_t feedforward_flag; } motor_settings;
    uint32_t feedback_epoch, feedback_sequence, command_feedback_epoch;
    uint32_t command_timeout_ms, last_command_ms;
    uint8_t sender_group, message_num, control_active, stop_flag;
} DJIMotorInstance;
static uint8_t DJIMotorFeedbackReady(DJIMotorInstance *m) { return m->feedback_sequence!=0; }
#include "../../../modules/motor/DJImotor/dji_pid_capture.c"

int main(void)
{
    FakeCAN can={&hcan1,1},other={&hcan2,1};
    DJIMotorInstance m={.motor_type=M3508,.motor_can_instance=&can,
        .feedback_sequence=1,.command_timeout_ms=20,.control_active=1,
        .stop_flag=MOTOR_ENABLED,.sender_group=1};
    m.measure.speed_aps=123; m.motor_controller.speed_PID.Improve=7;
    uint8_t frame[8]={0xFC,0x18}; /* -1000 */
    DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(1,frame,1);
    assert(g_pid_capture.count==0 && g_pid_capture.state==0);
    g_pid_capture_request=1;
    DJIMotorInstance wrong=m;wrong.motor_can_instance=&other;
    DJIPIDCaptureBegin(&wrong,1);DJIPIDCaptureSent(1,frame,1);
    assert(g_pid_capture.count==0);
    dwt.CYCCNT=UINT32_MAX-100;
    DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(4,frame,1);
    assert(g_pid_capture.count==0);
    DJIPIDCaptureSent(1,frame,1);
    assert(g_pid_capture.count==1 && g_pid_capture.samples[0].u==-1000);
    assert(g_pid_capture.samples[0].y==123 && g_pid_capture.error_flags==0);
    dwt.CYCCNT=99;m.feedback_sequence++;
    DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(1,frame,0);
    assert(g_pid_capture.samples[1].time_us_low==1 && g_pid_capture.error_flags==1);
    m.feedback_epoch++;
    DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(1,frame,1);
    assert(g_pid_capture.error_flags==7);
    g_pid_capture_request=2;DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(1,frame,1);
    assert(g_pid_capture.state==2 && g_pid_capture.count==3);
    g_pid_capture_request=1;m.command_feedback_epoch=m.feedback_epoch;
    for(unsigned i=0;i<DART_PID_CAPTURE_CAPACITY+10;i++) {
        dwt.CYCCNT+=168000;m.feedback_sequence++;
        DJIPIDCaptureBegin(&m,1);DJIPIDCaptureReference(&m,250,123);DJIPIDCaptureSent(1,frame,1);
    }
    assert(g_pid_capture.state==2 && g_pid_capture.count==DART_PID_CAPTURE_CAPACITY);
    assert(g_pid_capture.samples[7999].time_us_low==(uint16_t)(7999u*1000u));
    assert(sizeof(g_pid_capture)==64080);
    assert(g_pid_capture.error_flags==0 && g_pid_capture.repeated_feedback_count==0);
    assert(g_pid_capture_reference.count==8000 && g_pid_capture_reference.state==2);
    assert(g_pid_capture_reference.samples[7999]==250);
    assert(g_pid_capture.capture_id_low==g_pid_capture_reference.capture_id_low);
    puts("CHECKS_OK: idle, selection, signed final frame, CAN failure, epoch change, wrap, freeze, restart, capacity.");
}
