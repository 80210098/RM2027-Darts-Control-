#include "dart_vision.h"
#include "bsp_usb.h"
#include "robot_def.h"
#include "main.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
static uint8_t *usb_rx;
static uint8_t tx[DV_FEEDBACK_SIZE];
static uint32_t last_send;
static void Receive(uint16_t length)
{ DartVisionReceive(usb_rx,length); }
void DartVisionUSBInit(void)
{
    USB_Init_Config_s config={.tx_cbk=NULL,.rx_cbk=Receive};
    usb_rx=USBInit(config);last_send=0;
}
void DartVisionUSBPoll(uint32_t now)
{
    if((uint32_t)(now-last_send)<DART_VISION_STATUS_PERIOD_MS)return;
    float yaw;
    /* Do not report a default zero when the encoder/zero reference is invalid. */
    if(!DartVisionGetYawSnapshot(&yaw,now))return;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    USBD_CDC_HandleTypeDef *cdc=(USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if(hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED && cdc && cdc->TxState==0){
        DVEncodeYawFeedback(yaw,tx);
        if(CDC_Transmit_FS(tx,DV_FEEDBACK_SIZE)==USBD_OK)last_send=now;
    }
    __set_PRIMASK(mask);
}
