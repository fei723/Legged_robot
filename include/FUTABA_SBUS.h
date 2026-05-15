#ifndef FUTABA_SBUS_h
#define FUTABA_SBUS_h

#include <Arduino.h>
#include "robot_config.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#define SBUS_SIGNAL_OK          0x00
#define SBUS_SIGNAL_LOST        0x01
#define SBUS_SIGNAL_FAILSAFE    0x03
#define BAUDRATE 100000
#define port Serial2


class FUTABA_SBUS
{
	public:
		uint8_t sbusData[25];
		int16_t channels[18];
		int16_t servos[18];
		uint8_t  failsafe_status;
		int sbus_passthrough;
		int toChannels;
		
		// 映射后的数据
		float stick_right_x;   // CH1: 右摇杆左右 (-1.0 ~ 1.0)
		float stick_right_y;   // CH2: 右摇杆上下 (-1.0 ~ 1.0)
		float stick_left_y;    // CH3: 左摇杆上下 (-1.0 ~ 1.0)
		float stick_left_x;    // CH4: 左摇杆左右 (-1.0 ~ 1.0)
		uint8_t switch_ch5;    // CH5: 三档拨档 (0, 1, 2)
		uint8_t switch_ch6;    // CH6: 两档拨档 (0, 1)
		uint8_t switch_ch7;    // CH7: 两档拨档 (0, 1)
		uint8_t switch_ch8;    // CH8: 三档拨档 (0, 1, 2)
		float knob_ch9;        // CH9: 旋钮 (-1.0 ~ 1.0)
		float knob_ch10;       // CH10: 旋钮 (-1.0 ~ 1.0)
		
		void begin(void);
		int16_t Channel(uint8_t ch);
		uint8_t DigiChannel(uint8_t ch);
		void Servo(uint8_t ch, int16_t position);
		void DigiServo(uint8_t ch, uint8_t position);
		uint8_t Failsafe(void);
		void PassthroughSet(int mode);
		int PassthroughRet(void);
		void UpdateServos(void);
		void UpdateChannels(void);
		void FeedLine(void);
		void UpdateMappedData(void);
	private:
		uint8_t byte_in_sbus;
		uint8_t bit_in_sbus;
		uint8_t ch;
		uint8_t bit_in_channel;
		uint8_t bit_in_servo;
		uint8_t inBuffer[25];
		int bufferIndex;
		uint8_t inData;
		int feedState;

};

#endif
