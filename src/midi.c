/*
 * midi.c
 *
 *  Created on: 15 Dec 2019
 *      Author: samspencer
 */

#include "midi.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#ifdef USE_USB_MIDI
#include "tusb.h"
#endif

#define TRUE 	1
#define FALSE 	0
// Sizes of the data ring buffers
// These can probably be lowered to conserve RAM depending on the application speed
#define DMA_THRESHOLD_NUM	9
#define STATUS_BYTE_NUM 1

uint32_t sysExId = 0;
MidiChannel midiInChannel;	// MIDI in channel is set to omni by default
uint8_t numMidiInterfaces = 0;
// Optional application filter: returns TRUE to keep a received SysEx message off the thru outputs
static uint8_t (*mSysExThruFilter)(void *midiHandle) = NULL;

/*	PRIVATE FUNCTION PROTOTYPES			*/
/* MIDI DATA PFP*/
MidiStatusByte midi_getStatus(MidiDataType inType, MidiChannel inChannel);
uint8_t isChannelMessage(MidiDataType inType);
uint8_t midi_InputFilter(MidiInterface *midiHandle, MidiChannel inChannel);
uint8_t midi_ParseInput(MidiInterface* midiHandle);
void midi_ResetInput(MidiInterface* midiHandle);
void midi_LaunchCallback(MidiInterface* midiHandle);

// Short critical section used around the transmit queue and transmit state.
// The queue is appended to from the main loop and from timer interrupts (MIDI clock), and
// flushed from the UART transmit complete interrupt, so each access must be atomic.
static inline uint32_t midi_enterCritical(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	return primask;
}

static inline void midi_exitCritical(uint32_t primask)
{
	__set_PRIMASK(primask);
}

// A transmission is in progress if the library says so, or if the UART itself is still
// sending. The second check matters because txState can be set by application code, and
// txBuf must never be rewritten while the UART is transmitting from it.
static uint8_t midi_txBusy(MidiInterface *midiHandle)
{
	if(midiHandle->txState == MidiBusy)
	{
		return TRUE;
	}
	if(midiHandle->deviceType == UartMidi && midiHandle->uartHandle != NULL
			&& midiHandle->uartHandle->gState != HAL_UART_STATE_READY)
	{
		return TRUE;
	}
	return FALSE;
}

// Start (or restart) reception to idle over DMA.
// The DMA half transfer interrupt is disabled: it reports data while reception is still
// running, so the receive handler could not restart reception and the same bytes were
// then reported again by the transfer complete event.
static HAL_StatusTypeDef midi_startUartRx(MidiInterface *midiHandle)
{
	HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(midiHandle->uartHandle, midiHandle->rxRawBuf, MIDI_RAW_RX_BUF_SIZE);
	if(status == HAL_OK && midiHandle->uartHandle->hdmarx != NULL)
	{
		__HAL_DMA_DISABLE_IT(midiHandle->uartHandle->hdmarx, DMA_IT_HT);
	}
	return status;
}
unsigned midi_getSysExSize();

// -------------------- Clock -------------------- //
#ifdef USE_MIDI_CLOCK
/**
  * @brief
  * @param
  * @retval
  */
void midi_clockInit(MidiClockTx* midiClock)
{
	midiClock->subDivision = MidiClock4;
	midiClock->messageCounter = 0;
	midiClock->tempoLed = MIDI_CLOCK_NO_ASSIGN_INDEX;
	midiClock->statusLed = MIDI_CLOCK_NO_ASSIGN_INDEX;
	midiClock->switchIndex = MIDI_CLOCK_NO_ASSIGN_INDEX;
	midiClock->state = MidiClockStopped;
	midiClock->useLed = TRUE;

	for(uint8_t i=0; i<NUM_TAP_INTERVALS; i++)
	{
		midiClock->tapIntervals[i] = 0;
	}

	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		//midiClock->config->midiHandles[i] = NULL;
	}
	midi_clockSetTempo(midiClock, DEFAULT_CLOCK_BPM*10);
}

MidiErrorState midi_clockSetTempo(MidiClockTx* midiClock, uint16_t newTempo)
{
	if(newTempo < MIN_CLOCK_BPM * 10)
	{
		midiClock->bpm = MIN_CLOCK_BPM * 10;
	}
	else if(newTempo > MAX_CLOCK_BPM * 10)
	{
		midiClock->bpm = MAX_CLOCK_BPM * 10;
	}
	else
	{
		midiClock->bpm = newTempo;
	}

	// 24 ppqn for MIDI clock gives the formula:
	// period = (60 / bpm) * 10000000 / 24
	// period = 25000000 / bpm
	uint32_t newPeriod = round((25000000 / midiClock->bpm)) - 1;
	midiClock->clockTim->Instance->ARR = newPeriod;
	midiClock->clockTim->Init.Period = (uint16_t)newPeriod;
	midiClock->clockTim->Instance->CNT = 0;
	return MidiOk;
}

void midi_clockStart(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockRunning;
	__HAL_TIM_SET_COUNTER(midiClock->clockTim, 0);
	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		if(midiClock->config->midiHandles[i] == NULL)
		{
			break;
		}
		midi_Send(midiClock->config->midiHandles[i], Start, 0, 0, 0);
	}
	HAL_TIM_Base_Start_IT(midiClock->clockTim);

}

void midi_clockStop(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockStopped;
	HAL_TIM_Base_Stop_IT(midiClock->clockTim);
	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		if(midiClock->config->midiHandles[i] == NULL)
		{
			break;
		}
		midi_Send(midiClock->config->midiHandles[i], Stop, 0, 0, 0);
	}
}

// Resumes the MIDI clock timer without sending a start messages
void midi_clockResume(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockRunning;
	HAL_TIM_Base_Start_IT(midiClock->clockTim);
}

// Stops the MIDI clock timer without sending a stop message
void midi_clockPause(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockStopped;
	HAL_TIM_Base_Stop_IT(midiClock->clockTim);
}

void midi_clockSendStop(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockStopped;
	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		if(midiClock->config->midiHandles[i] == NULL)
		{
			break;
		}
		midi_Send(midiClock->config->midiHandles[i], Stop, 0, 0, 0);
	}
}

void midi_clockSendStart(MidiClockTx* midiClock)
{
	midiClock->state = MidiClockRunning;
	__HAL_TIM_SET_COUNTER(midiClock->clockTim, 0);
	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		if(midiClock->config->midiHandles[i] == NULL)
		{
			break;
		}
		midi_Send(midiClock->config->midiHandles[i], Start, 0, 0, 0);
	}
}

void midi_clockSend(MidiClockTx* midiClock)
{
	for(uint8_t i = 0; i<numMidiInterfaces; i++)
	{
		if(midiClock->config->midiHandles[i] != NULL && midiClock->config->midiHandles[i]->active)
		{
			midi_Send(midiClock->config->midiHandles[i], Clock, 0, 0, 0);
		}
	}
	midiClock->messageCounter++;
}

void midi_clockTapTempoUpdate(MidiClockTx* midiClock)
{
	// Update the most recent tap interval
	midiClock->lastTapTime = HAL_GetTick() - midiClock->lastTapTime;

	// If the last tap was longer than the timeout duration, restart the clock to sync the downbeat
	if(midiClock->lastTapTime < MIDI_CLOCK_TAP_TIMEOUT)
	{
		// Increment the index and update the oldest tap interval

		midiClock->tapIntervals[midiClock->tapIntervalIndex] = midiClock->lastTapTime;
		midiClock->tapIntervalIndex++;
		if(midiClock->tapIntervalIndex == NUM_TAP_INTERVALS)
		{
			midiClock->tapIntervalIndex = 0;
		}
		// Average the tap tempo with a greater weighting towards the latest tap
		float tapAverage = 0;
		uint8_t indexCounter = 0;
		for(uint8_t i=0; i<NUM_TAP_INTERVALS; i++)
		{
			if(midiClock->tapIntervals[i] > 0)
			{
				tapAverage += midiClock->tapIntervals[i];
				indexCounter++;
			}
		}
		tapAverage = (tapAverage / indexCounter);
		uint16_t newBpm = round(10000/(tapAverage/60));
		midi_clockSetTempo(midiClock, newBpm);

	}
	else
	{
		for(uint8_t i=0; i<NUM_TAP_INTERVALS; i++)
		{
			midiClock->tapIntervals[i] = 0;
			midiClock->tapIntervalIndex = 0;
		}
		midiClock->clockTim->Instance->CNT = 0;
		midi_clockSend(midiClock);
		HAL_TIM_Base_Start_IT(midiClock->clockTim);
	}
	midiClock->lastTapTime = HAL_GetTick();
}

void midi_turnOffMidiClock(MidiClockTx* midiClock)
{
	for(uint8_t i=0; i<NUM_TAP_INTERVALS; i++)
		{
			midiClock->tapIntervals[i] = 0;
			midiClock->tapIntervalIndex = 0;
		}
	midiClock->clockTim->Instance->CNT = 0;
	midiClock->state = MidiClockStopped;
	HAL_TIM_Base_Stop_IT(midiClock->clockTim);
}
#endif

// --------------- Init and Config --------------- //

MidiErrorState midi_init(	MidiInterface* midiHandle, UART_HandleTypeDef* uartHandle, MidiDeviceType type,
		MidiChannel setChannel, MidiInterfaceDirection direction, uint8_t* ptrRxBuf,
		uint16_t size)
{
	// Assign data to the passed handle
	midiHandle->direction = direction;
	midiHandle->uartHandle = uartHandle;
	midiHandle->channel = setChannel;
	midiHandle->deviceType = type;
	midiHandle->newMessage = FALSE;
	midiHandle->txDataPending = FALSE;
	midiHandle->txState = MidiReady;
	midiHandle->numThruHandles = 0;

	if(type == UartMidi)
	{
		CLEAR_BIT(midiHandle->uartHandle->Instance->CR1, (USART_CR1_RXNEIE_RXFNEIE | USART_CR1_PEIE));
		CLEAR_BIT(midiHandle->uartHandle->Instance->CR3, (USART_CR3_EIE | USART_CR3_RXFTIE));

		/* In case of reception waiting for IDLE event, disable also the IDLE IE interrupt source */
		if (midiHandle->uartHandle->ReceptionType == HAL_UART_RECEPTION_TOIDLE)
		{
			CLEAR_BIT(midiHandle->uartHandle->Instance->CR1, USART_CR1_IDLEIE);
		}

		READ_REG(midiHandle->uartHandle->Instance->ISR);
		READ_REG(midiHandle->uartHandle->Instance->RDR);
		/* At end of Rx process, restore huart->RxState to Ready */
		midiHandle->uartHandle->RxState = HAL_UART_STATE_READY;
		midiHandle->uartHandle->ReceptionType = HAL_UART_RECEPTION_STANDARD;

		/* Reset RxIsr function pointer */
		midiHandle->uartHandle->RxISR = NULL;
		// Once the error has been handled, restart
	}

#ifndef USE_UART_FIFO
	//Initialize the buffers
	midiHandle->rxBuf.buffer = ptrRxBuf;
	midi_initRingBuffer(&midiHandle->rxBuf, size);
	midiHandle->txBufIndex = 0;
	midiHandle->txQueueIndex = 0;
#endif

	// Assign NULL pointers to all callbacks to prevent hard faults (by checking for NULL)
	midiHandle->mNoteOffCallback = NULL;
	midiHandle->mNoteOnCallback = NULL;
	midiHandle->mAfterTouchPolyCallback = NULL;
	midiHandle->mControlChangeCallback = NULL;
	midiHandle->mProgramChangeCallback = NULL;
	midiHandle->mAfterTouchChannelCallback = NULL;
	midiHandle->mPitchBendCallback = NULL;
	midiHandle->mSystemExclusiveCallback = NULL;
	midiHandle->mTimeCodeQuarterFrameCallback = NULL;
	midiHandle->mSongPositionCallback = NULL;
	midiHandle->mSongSelectCallback = NULL;
	midiHandle->mTuneRequestCallback = NULL;
	midiHandle->mClockCallback = NULL;
	midiHandle->mStartCallback = NULL;
	midiHandle->mContinueCallback = NULL;
	midiHandle->mStopCallback = NULL;
	midiHandle->mActiveSensingCallback = NULL;
	midiHandle->mSystemResetCallback = NULL;
	numMidiInterfaces++;
	return MidiOk;
}

MidiErrorState midi_begin(MidiInterface* midiHandle)
{
	midiHandle->active = TRUE;
	midiHandle->newMessage = FALSE;
	midiHandle->txDataPending = FALSE;
	midiHandle->txState = MidiReady;
	if(midiHandle->direction != MidiOutOnly)
	{
		// Set the state to waiting for the status byte
		if(midiHandle->deviceType == UartMidi)
		{
			//HAL_UART_AbortReceive_IT(midiHandle->uartHandle);
			HAL_UART_DMAStop(midiHandle->uartHandle);
			// Wait until uart is ready
			//__HAL_UART_CLEAR_OREFLAG(midiHandle->uartHandle);
			//while(HAL_UART_GetState(midiHandle->uartHandle) != HAL_UART_STATE_READY);
			HAL_UART_DeInit(midiHandle->uartHandle);
        	HAL_UART_Init(midiHandle->uartHandle);
			if(midi_startUartRx(midiHandle) != HAL_OK)
			//if(HAL_UART_Receive_IT(midiHandle->uartHandle, midiHandle->rxRawBuf, STATUS_BYTE_NUM) != HAL_OK)
			{
				return MidiHalError;
			}
		}
		else if(midiHandle->deviceType == UsbMidi)
		{
			//USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
			//USBD_MIDI_ReceivePacket(&hUsbDeviceFS);
		}
	}
	return MidiOk;
}

MidiErrorState midi_assignSysExId(uint32_t id)
{
	// ensure that ID is no longer than 3 bytes
	if(id > 0xffffff)
	{
		return MidiParamError;
	}
	sysExId = id;
	return MidiOk;
}

void midi_assignChannel(uint8_t newChannel)
{
	if(newChannel <= 16)
	{
		midiInChannel = newChannel;
	}
}

// ---------------------- IO --------------------- //

/**
  * @brief System Clock Configuration
  * @param none
  * @retval None
  */
void midi_SendNoteOn(MidiInterface *midiHandle, MidiDataByte  inNoteNumber,
				MidiDataByte  inVelocity, MidiChannel inChannel)
{
	midi_Send(midiHandle, NoteOn, inNoteNumber, inVelocity, inChannel);
}

/**
  * @brief System Clock Configuration
  * @param none
  * @retval None
  */
void midi_SendNoteOff(	MidiInterface *midiHandle, MidiDataByte  inNoteNumber,
					MidiDataByte  inVelocity, MidiChannel inChannel)
{
	midi_Send(midiHandle, NoteOff, inNoteNumber, inVelocity, inChannel);
}

/**
  * @brief System Clock Configuration
  * @param none
  * @retval None
  */
void midi_SendProgramChange(	MidiInterface *midiHandle, MidiDataByte  inProgramNumber,
						MidiChannel inChannel)
{
	midi_Send(midiHandle, ProgramChange, inProgramNumber, NULL_BYTE, inChannel);
}

/**
  * @brief System Clock Configuration
  * @param none
  * @retval None
  */
void midi_SendControlChange( MidiInterface *midiHandle, MidiDataByte  inControlNumber,
						MidiDataByte  inControlValue, MidiChannel inChannel)
{
	midi_Send(midiHandle, ControlChange, inControlNumber, inControlValue, inChannel);
}


// ------------------ Input ----------------- //
MidiErrorState midi_read(MidiInterface *midiHandle)
{
	/*
	// Check to see if any new complete messages have been received
	if(midiHandle->newMessage)
	{
		while(midiHandle->newMessage)
		{
			uint16_t numBytes = 0;
			// Get the oldest status byte in the buffer
			MidiStatusByte status = 0;
			MidiDataByte d1 = 0;
			MidiDataByte d2 = 0;
			midi_ringBufferGet(&midiHandle->rxBuf, &status);
			uint8_t upperNibble = status & 0xf0;

			// Channel Voice messages
			if(upperNibble != 0xf0)
			{
				// Extract the channel from the lower nibble of the status byte
				// This must be offset by one to account for the zero indexing
				uint8_t channel = (status & 0x0f) + 1;

				// Program change is the only channel voice message which uses 1 data byte
				// All other channel voice messages require 2 data bytes to be received
				switch (upperNibble)
				{
				case NoteOff:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					midi_ringBufferGet(&midiHandle->rxBuf, &d2);
					numBytes += 3;
					if(midiInChannel == MIDI_CHANNEL_OMNI || midiInChannel == channel)
					{
						if(midiHandle->mNoteOffCallback != NULL)
						{
							midiHandle->mNoteOffCallback(midiHandle, channel, d1, d2);
						}
					}
					break;
				case NoteOn:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					midi_ringBufferGet(&midiHandle->rxBuf, &d2);
					numBytes += 3;
					if(midiInChannel == MIDI_CHANNEL_OMNI || midiInChannel == channel)
					{
						if(midiHandle->mNoteOnCallback != NULL)
						{
							midiHandle->mNoteOnCallback(midiHandle, channel, d1, d2);
						}
					}
					break;
				case AfterTouchPoly:

					break;
				case ControlChange:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					midi_ringBufferGet(&midiHandle->rxBuf, &d2);
					numBytes += 3;
					if(midiInChannel == MIDI_CHANNEL_OMNI || midiInChannel == channel)
					{
						if(midiHandle->mControlChangeCallback != NULL)
						{
							midiHandle->mControlChangeCallback(midiHandle, channel, d1, d2);
						}
					}
					break;
				case ProgramChange:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					numBytes += 2;
					if(midiInChannel == MIDI_CHANNEL_OMNI || midiInChannel == channel)
					{
						if(midiHandle->mProgramChangeCallback != NULL)
						{
							midiHandle->mProgramChangeCallback(midiHandle, channel, d1);
						}
					}
					break;
				case AfterTouchChannel:

					break;
				case PitchBend:

					break;
				}
				uint8_t thruPacket[] = {status, d1, d2};
				for(int i=0; i<numMidiInterfaces; i++)
				{
					if(midiHandle->thruHandles[i] != NULL && midiHandle->numThruHandles > 0 && midiHandle->thruHandles[i]->active)
					{
						// Check that there is enough room in the queue
						if(midiHandle->thruHandles[i]->txQueueIndex <  (MIDI_TX_QUEUE_SIZE-1-numBytes))
						{
							for(int j=0; j<numBytes; j++)
							{
								midiHandle->thruHandles[i]->txQueue[midiHandle->thruHandles[i]->txQueueIndex + j] = thruPacket[j];
							}
							midiHandle->thruHandles[i]->txQueueIndex += numBytes;
						}
					}
				}
			}

			// System Common and System Real-Time messages
			else
			{
				uint8_t thruPacket[3];
				uint8_t idByte1 = 0, idByte2 = 0, idByte3 = 0;
				uint16_t beats;
				switch (status)
				{
				case SystemExclusive:
					midi_ringBufferGet(&midiHandle->rxBuf, &idByte1);
					midi_ringBufferGet(&midiHandle->rxBuf, &idByte2);
					midi_ringBufferGet(&midiHandle->rxBuf, &idByte3);
					// Upon receiving valid SysEx message, check against the SysEx ID for reception
 					if(	idByte1 == ((sysExId>>16) & 0xff) &&
							idByte2 == ((sysExId>>8) & 0xff) &&
							idByte3 == ((sysExId) & 0xff))
					{
						// Get the number of bytes available in the message
						uint16_t dataLen = midi_numDataRingBuffer(&midiHandle->rxBuf) - 1;
						if(midiHandle->mSystemExclusiveCallback != NULL)
						{
							midiHandle->mSystemExclusiveCallback(midiHandle, dataLen);
							// Fetch the last byte to handle the SysEx end byte
						}
						//midi_numDataRingBuffer(&midiHandle->rxBuf);
						// TODO thru handling for sysex
						numBytes = 0;
					}
					break;
				case TimeCodeQuarterFrame:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					if(midiHandle->mTimeCodeQuarterFrameCallback != NULL)
					{
						midiHandle->mTimeCodeQuarterFrameCallback(midiHandle, d1);
					}
					numBytes = 2;
					thruPacket[0] = status;
					thruPacket[1] = d1;
					break;
				case SongSelect:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					if(midiHandle->mSongSelectCallback != NULL)
					{
						midiHandle->mSongSelectCallback(midiHandle, d1);
					}
					numBytes = 2;
					thruPacket[0] = status;
					thruPacket[1] = d1;
					break;
				case SongPosition:
					midi_ringBufferGet(&midiHandle->rxBuf, &d1);
					midi_ringBufferGet(&midiHandle->rxBuf, &d2);
					beats = (d2 << 8 & 0xff) | (d1 & 0xff);
					if(midiHandle->mSongPositionCallback != NULL)
					{
						midiHandle->mSongPositionCallback(midiHandle, beats);
					}
					numBytes = 3;
					thruPacket[0] = status;
					thruPacket[1] = d1;
					thruPacket[2] = d2;
					break;
				case TuneRequest:
					if(midiHandle->mTuneRequestCallback != NULL)
					{
						midiHandle->mTuneRequestCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case Clock:
					if(midiHandle->mClockCallback != NULL)
					{
						midiHandle->mClockCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case Start:
					if(midiHandle->mStartCallback != NULL)
					{
						midiHandle->mStartCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case Continue:
					if(midiHandle->mContinueCallback != NULL)
					{
						midiHandle->mContinueCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case Stop:
					if(midiHandle->mStopCallback != NULL)
					{
						midiHandle->mStopCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case ActiveSensing:
					if(midiHandle->mActiveSensingCallback != NULL)
					{
						midiHandle->mActiveSensingCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				case SystemReset:
					if(midiHandle->mSystemResetCallback != NULL)
					{
						midiHandle->mSystemResetCallback(midiHandle);
					}
					numBytes = 1;
					thruPacket[0] = status;
					break;
				}
				for(int i=0; i<numMidiInterfaces; i++)
				{
					if(midiHandle->thruHandles[i] != NULL && midiHandle->numThruHandles > 0 && midiHandle->thruHandles[i]->active)
					{
						// Check that there is enough room in the queue
						if(midiHandle->thruHandles[i]->txQueueIndex <  (MIDI_TX_QUEUE_SIZE-1-numBytes))
						{
							for(int j=0; j<numBytes; j++)
							{
								midiHandle->thruHandles[i]->txQueue[midiHandle->thruHandles[i]->txQueueIndex + j] = thruPacket[j];
							}
							midiHandle->thruHandles[i]->txQueueIndex += numBytes;
						}
					}
				}
			}

			// If there are no new messages, reset the newMessage flag
			if(midi_ringBufferEmpty(&midiHandle->rxBuf))
			{
				midiHandle->newMessage = FALSE;
			}
		}
		for(int i=0; i<numMidiInterfaces; i++)
		{
			// Check that the thru handle is valid
			if( midiHandle->thruHandles[i] != NULL && midiHandle->thruHandles[i]->active
					&& (midiHandle->thruHandles[i]->direction == MidiOutOnly|| midiHandle->thruHandles[i]->direction == MidiFull))
			{
				midi_sendPacket(midiHandle->thruHandles[i]);
				midiHandle->thruHandles[i]->txQueueIndex = 0;
			}
		}
		return MidiOk;
	}
	return MidiNoData;
	*/
	return MidiOk;
}

void midi_Read(MidiInterface *midiHandle)
{
	if(midiInChannel >= MIDI_CHANNEL_OFF)
	{
		return;
	}
	if(!midi_ParseInput(midiHandle))
	{
		return;
	}
	if(midi_InputFilter(midiHandle, midiInChannel))
	{
		midi_LaunchCallback(midiHandle);
	}
	// SysEx is forwarded whole, as received (F0 ... F7). Incomplete messages are not forwarded,
	// and the application filter can keep its own frames (such as Device Link) off thru.
	uint8_t isSysEx = (midiHandle->message.type == SystemExclusive);
	uint16_t sysExLen = midiHandle->message.length;
	if(isSysEx)
	{
		if(sysExLen < 2 || sysExLen > MIDI_MAX_SYSEX_SIZE
				|| midiHandle->message.sysexArray[0] != SystemExclusive
				|| midiHandle->message.sysexArray[sysExLen - 1] != SystemExclusiveEnd
				|| (mSysExThruFilter != NULL && mSysExThruFilter(midiHandle)))
		{
			return;
		}
	}
	// Thru handling
	for(int i=0; i<numMidiInterfaces; i++)
	{
		// Check that the thru handle is valid
		if( midiHandle->thruHandles[i] != NULL && midiHandle->thruHandles[i]->active
				&& midiHandle->thruHandles[i]->direction != MidiInOnly)
		{
			if(isSysEx)
			{
				midi_SendSysExRaw(midiHandle->thruHandles[i], midiHandle->message.sysexArray, sysExLen);
			}
			else
			{
				midi_Send(	midiHandle->thruHandles[i], midiHandle->message.type, midiHandle->message.data1,
								midiHandle->message.data2, midiHandle->message.channel);
			}
		}
	}
}

/**
  * @brief	Sets the filter that decides which received SysEx messages are kept off the thru outputs
  * @param	Function returning TRUE to block the message in midiHandle->message, or NULL for no filter
  */
void midi_setSysExThruFilter(uint8_t (*fptr)(void *midiHandle))
{
	mSysExThruFilter = fptr;
}

/*
 * Special use case of the MIDI library. This read copies all received valid MIDI data to the provided buffer.
 * This is useful for chips that are acting as a MIDI bridge/expander, and don't require callbacks.
 * It is the responsibility of the calling function to ensure the buffer is large enough/empty,
 * otherwise data may be dropped and/or overwritten.
 * Note that no channel checking is performed, only checks for valid MIDI commands
 */
MidiErrorState midi_readCustom(MidiInterface *midiHandle, uint8_t* buf, uint16_t* numCopiedBytes)
{
	// Check to see if any new complete messages have been received
	if(midiHandle->newMessage)
	{
		uint16_t numBytes = 0;
		while(midiHandle->newMessage)
		{
			// Get the oldest status byte in the buffer
			midi_ringBufferGet(&midiHandle->rxBuf, &buf[numBytes]);
			int numMsgBytes = midi_numDataBytesForMessage(buf[numBytes]);
			numBytes++;

			if(numMsgBytes == 1)
			{
				midi_ringBufferGet(&midiHandle->rxBuf, &buf[numBytes]);
				numBytes++;
			}
			else if(numMsgBytes == 2)
			{
				midi_ringBufferGet(&midiHandle->rxBuf, &buf[numBytes]);
				numBytes++;
				midi_ringBufferGet(&midiHandle->rxBuf, &buf[numBytes]);
				numBytes++;
			}
			else if(numMsgBytes == -1)
			{
				// First, check the number of bytes that are in the sysxex message.
				uint16_t numSysExBytes = midi_numDataRingBuffer(&midiHandle->rxBuf);
				for(int i=0; i<numSysExBytes; i++)
				{
					midi_ringBufferGet(&midiHandle->rxBuf, &buf[numBytes]);
					numBytes++;
				}

			}

			// If there are no new messages, reset the newMessage flag
			if(midi_ringBufferEmpty(&midiHandle->rxBuf))
			{
				midiHandle->newMessage = FALSE;
			}
		}
		*numCopiedBytes = numBytes;
		return MidiOk;
	}
	return MidiNoData;
}

uint8_t midi_InputFilter(MidiInterface *midiHandle, MidiChannel inChannel)
{
	// This method handles recognition of channel

	// First, check if the received message is Channel
	if (midiHandle->message.type >= NoteOff && midiHandle->message.type <= PitchBend)
	{
		// Then we need to know if we listen to it
		if ((midiHandle->message.channel+1 == inChannel) ||
			(inChannel == MIDI_CHANNEL_OMNI))
		{
			return true;
		}
		else
		{
			// We don't listen to this channel
			return false;
		}
	}
	else
	{
		// System messages are always received
		return true;
	}
}

uint8_t midi_ParseInput(MidiInterface* midiHandle)
{
	// Parsing algorithm:
	// Get a byte from the serial buffer.
	// If there is no pending message to be recomposed, start a new one.
	//  - Find type and channel (if pertinent)
	//  - Look for other bytes in buffer, call parser recursively,
	//    until the message is assembled or the buffer is empty.
	// Else, add the extracted byte to the pending message, and check validity.
	// When the message is done, store it.

	uint8_t extracted;
	if(midiHandle->deviceType == UartMidi)
	{
		if(midi_ringBufferGet(&midiHandle->rxBuf, &extracted) != MIDI_BUFFER_OK)
			return 0;
	}
	else if(midiHandle->deviceType == UsbMidi)
	{
		if(!tud_midi_stream_read(&extracted, 1))
		{
			return 0;
		}
	}

	// Ignore Undefined
	if (extracted == Undefined)
		midi_ParseInput(midiHandle);

	// A status byte ends an unfinished message, so a damaged message cannot swallow the ones after it.
	// Exceptions: real time bytes, and the F7 that closes a SysEx
	if (midiHandle->pendingMessageIndex != 0 && extracted >= 0x80 && extracted < Clock
			&& !(extracted == SystemExclusiveEnd && midiHandle->pendingMessage[0] == SystemExclusive))
	{
		midi_ResetInput(midiHandle);
	}

	if (midiHandle->pendingMessageIndex == 0)
	{
		// Start a new pending message
		midiHandle->pendingMessage[0] = extracted;

		const MidiDataType pendingType = midi_getStatusType(midiHandle->pendingMessage[0]);

		switch (pendingType)
		{
			// 1 byte messages
			case Start:
			case Continue:
			case Stop:
			case Clock:
			case ActiveSensing:
			case SystemReset:
			case TuneRequest:
					// Handle the message type directly here.
					midiHandle->message.type    = pendingType;
					midiHandle->message.channel = 0;
					midiHandle->message.data1   = 0;
					midiHandle->message.data2   = 0;
					midiHandle->message.valid   = true;

					// Do not reset all input attributes, Running Status must remain unchanged.
					// We still need to reset these
					midiHandle->pendingMessageIndex = 0;
					midiHandle->pendingNumData = 0;

					return true;
					break;

			// 2 bytes messages
			case ProgramChange:
			case AfterTouchChannel:
			case TimeCodeQuarterFrame:
			case SongSelect:
					midiHandle->pendingNumData = 2;
					break;

			// 3 bytes messages
			case NoteOn:
			case NoteOff:
			case ControlChange:
			case PitchBend:
			case AfterTouchPoly:
			case SongPosition:
					midiHandle->pendingNumData = 3;
					break;

			// No SysEx is open, so there is nothing to end
			case SystemExclusiveEnd:
					midi_ResetInput(midiHandle);
					return false;
					break;

			case SystemExclusive:
					// The message can be any length
					// between 3 and MIDI_MAX_SYSEX_SIZE bytes
					midiHandle->pendingNumData = MIDI_MAX_SYSEX_SIZE;
					midiHandle->message.sysexArray[0] = pendingType;
					break;

			case InvalidType:
			default:
					midiHandle->pendingMessageIndex = 0;
					midiHandle->pendingNumData = 0;
					return false;
					break;
		}

		if (midiHandle->pendingMessageIndex >= (midiHandle->pendingNumData - 1))
		{
			// Reception complete
			midiHandle->message.type    = pendingType;
			midiHandle->message.channel = midi_getStatusType(midiHandle->pendingMessage[0]);
			midiHandle->message.data1   = midiHandle->pendingMessage[1];
			midiHandle->message.data2   = 0; // Completed new message has 1 data byte
			midiHandle->message.length  = 1;

			midiHandle->pendingMessageIndex = 0;
			midiHandle->pendingNumData = 0;
			midiHandle->message.valid = true;

			return true;
		}
		else
		{
			// Waiting for more data
			midiHandle->pendingMessageIndex++;
		}

		return midi_ParseInput(midiHandle);
	}
	else
	{
		// First, test if this is a status byte
		if (extracted >= 0x80)
		{
			// Reception of status bytes in the middle of an uncompleted message
			// are allowed only for interleaved Real Time message or EOX
			switch (extracted)
			{
					case Clock:
					case Start:
					case Continue:
					case Stop:
					case ActiveSensing:
					case SystemReset:

						// Here we will have to extract the one-byte message,
						// pass it to the structure for being read outside
						// the MIDI class, and recompose the message it was
						// interleaved into. Oh, and without killing the running status..
						// This is done by leaving the pending message as is,
						// it will be completed on next calls.

						midiHandle->message.type    = (MidiDataType)extracted;
						midiHandle->message.data1   = 0;
						midiHandle->message.data2   = 0;
						midiHandle->message.channel = 0;
						midiHandle->message.length  = 1;
						midiHandle->message.valid   = true;

						return true;

						// Exclusive
					case SystemExclusive:
					case SystemExclusiveEnd:
						if ((midiHandle->message.sysexArray[0] == SystemExclusive)
						||  (midiHandle->message.sysexArray[0] == SystemExclusiveEnd))
						{
							// Store the last byte (EOX)
							midiHandle->message.sysexArray[midiHandle->pendingMessageIndex++] = extracted;
							midiHandle->message.type = SystemExclusive;

							// Get length
							midiHandle->message.data1   = midiHandle->pendingMessageIndex & 0xff; // LSB
							midiHandle->message.data2   = (uint8_t)(midiHandle->pendingMessageIndex >> 8);   // MSB
							midiHandle->message.channel = 0;
							midiHandle->message.length  = midiHandle->pendingMessageIndex;
							midiHandle->message.valid   = true;

							midi_ResetInput(midiHandle);

							return true;
						}
						
						else
						{
							// Well well well.. error.
							//mLastError |= 1UL << ErrorParse; // set the error bits
							//if (midiHandle->mErrorCallback)
									//mErrorCallback(mLastError); // LCOV_EXCL_LINE

							midi_ResetInput(midiHandle);
							return false;
						}
					default:
						break; // LCOV_EXCL_LINE - Coverage blind spot
			}
		}

		// Add extracted data byte to pending message
		if ((midiHandle->pendingMessage[0] == SystemExclusive)
		||  (midiHandle->pendingMessage[0] == SystemExclusiveEnd))
		{
			midiHandle->message.sysexArray[midiHandle->pendingMessageIndex] = extracted;
		}
		else
		{
			midiHandle->pendingMessage[midiHandle->pendingMessageIndex] = extracted;
		}

		// Now we are going to check if we have reached the end of the message
		if (midiHandle->pendingMessageIndex >= (midiHandle->pendingNumData - 1))
		{
			// SysEx larger than the allocated buffer size,
			// Split SysEx like so:
			//   first:  0xF0 .... 0xF0
			//   midlle: 0xF7 .... 0xF0
			//   last:   0xF7 .... 0xF7

			if ((midiHandle->pendingMessage[0] == SystemExclusive)
			||  (midiHandle->pendingMessage[0] == SystemExclusiveEnd))
			{
					uint8_t lastByte = midiHandle->message.sysexArray[MIDI_MAX_SYSEX_SIZE - 1];
					midiHandle->message.sysexArray[MIDI_MAX_SYSEX_SIZE - 1] = SystemExclusive;
					midiHandle->message.type = SystemExclusive;

					// Get length
					midiHandle->message.data1   =MIDI_MAX_SYSEX_SIZE & 0xff; // LSB
					midiHandle->message.data2   = (uint8_t)(MIDI_MAX_SYSEX_SIZE >> 8); // MSB
					midiHandle->message.channel = 0;
					midiHandle->message.length  = MIDI_MAX_SYSEX_SIZE;
					midiHandle->message.valid   = true;

					// No need to check against the inputChannel,
					// SysEx ignores input channel
					midi_LaunchCallback(midiHandle);

					midiHandle->message.sysexArray[0] = SystemExclusiveEnd;
					midiHandle->message.sysexArray[1] = lastByte;

					midiHandle->pendingMessageIndex = 2;

					return false;
			}


			midiHandle->message.type = midi_getStatusType(midiHandle->pendingMessage[0]);

			if (isChannelMessage(midiHandle->message.type))
					midiHandle->message.channel = midiHandle->pendingMessage[0] & 0x0f;
			else
					midiHandle->message.channel = 0;

			midiHandle->message.data1 = midiHandle->pendingMessage[1];
			// Save data2 only if applicable
			midiHandle->message.data2 = midiHandle->pendingNumData == 3 ? midiHandle->pendingMessage[2] : 0;

			// Reset local variables
			midiHandle->pendingMessageIndex = 0;
			midiHandle->pendingNumData = 0;

			midiHandle->message.valid = true;

			return true;
		}
		else
		{
			// Then update the index of the pending message.
			midiHandle->pendingMessageIndex++;

			return midi_ParseInput(midiHandle);
		}
	}
	return false;
}

void midi_ResetInput(MidiInterface* midiHandle)
{
    midiHandle->pendingMessageIndex = 0;
    midiHandle->pendingNumData = 0;
    //mRunningStatus_RX = InvalidType;
}

void midi_LaunchCallback(MidiInterface* midiHandle)
{
	// The order is mixed to allow frequent messages to trigger their callback faster.
	switch (midiHandle->message.type)
	{
			// Notes
		case NoteOff:               if (midiHandle->mNoteOffCallback != NULL)               midiHandle->mNoteOffCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1, midiHandle->message.data2);   break;
		case NoteOn:                if (midiHandle->mNoteOnCallback != NULL)                midiHandle->mNoteOnCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1, midiHandle->message.data2);    break;

			// Real-time messages
		case Clock:                 if (midiHandle->mClockCallback != NULL)                 midiHandle->mClockCallback(midiHandle);           break;
		case Start:                 if (midiHandle->mStartCallback != NULL)                 midiHandle->mStartCallback(midiHandle);           break;
		case Continue:              if (midiHandle->mContinueCallback != NULL)              midiHandle->mContinueCallback(midiHandle);        break;
		case Stop:                  if (midiHandle->mStopCallback != NULL)                  midiHandle->mStopCallback(midiHandle);            break;
		case ActiveSensing:         if (midiHandle->mActiveSensingCallback != NULL)         midiHandle->mActiveSensingCallback(midiHandle);   break;

			// Continuous controllers
		case ControlChange:         if (midiHandle->mControlChangeCallback != NULL)         midiHandle->mControlChangeCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1, midiHandle->message.data2);    break;
		case PitchBend:             if (midiHandle->mPitchBendCallback != NULL)             midiHandle->mPitchBendCallback(midiHandle, midiHandle->message.channel, (int)((midiHandle->message.data1 & 0x7f) | ((midiHandle->message.data2 & 0x7f) << 7)) + MIDI_PITCHBEND_MIN); break;
		case AfterTouchPoly:        if (midiHandle->mAfterTouchPolyCallback != NULL)        midiHandle->mAfterTouchPolyCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1, midiHandle->message.data2);    break;
		case AfterTouchChannel:     if (midiHandle->mAfterTouchChannelCallback != NULL)     midiHandle->mAfterTouchChannelCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1);    break;

		case ProgramChange:         if (midiHandle->mProgramChangeCallback != NULL)         midiHandle->mProgramChangeCallback(midiHandle, midiHandle->message.channel, midiHandle->message.data1);    break;
		case SystemExclusive:       if (midiHandle->mSystemExclusiveCallback != NULL)       midiHandle->mSystemExclusiveCallback(midiHandle, midi_getSysExSize(midiHandle));    break;

			// Occasional messages
		case TimeCodeQuarterFrame:  if (midiHandle->mTimeCodeQuarterFrameCallback != NULL)  midiHandle->mTimeCodeQuarterFrameCallback(midiHandle, midiHandle->message.data1);    break;
		case SongPosition:          if (midiHandle->mSongPositionCallback != NULL)          midiHandle->mSongPositionCallback(midiHandle, (unsigned)((midiHandle->message.data1 & 0x7f) | ((midiHandle->message.data2 & 0x7f) << 7)));    break;
		case SongSelect:            if (midiHandle->mSongSelectCallback != NULL)            midiHandle->mSongSelectCallback(midiHandle, midiHandle->message.data1);    break;
		case TuneRequest:           if (midiHandle->mTuneRequestCallback != NULL)           midiHandle->mTuneRequestCallback(midiHandle);    break;

		case SystemReset:           if (midiHandle->mSystemResetCallback != NULL)           midiHandle->mSystemResetCallback(midiHandle);    break;

		case InvalidType:
		default:
			break; // LCOV_EXCL_LINE - Unreacheable code, but prevents unhandled case warning.
	}
}

unsigned midi_getSysExSize(MidiInterface* midiHandle) 
{
	const unsigned size = (midiHandle->message.data2) << 8 | midiHandle->message.data1;
	return size > MIDI_MAX_SYSEX_SIZE ? MIDI_MAX_SYSEX_SIZE : size;
}

// ------------------ Events ----------------- //
/**
  * @brief
  * @param
  * @retval
  */
void midi_txUartHandler(MidiInterface* midiHandle)
{
	// When a transfer has completed, check if more data is available to transfer, if so, transfer it.

	if(midiHandle->txQueueIndex == 0)
	{
		midiHandle->txState = MidiReady;
		return;
	}
	// If not, then set the state flag to ready to indicate that a new packet transfer may commence
	midiHandle->txState = MidiReady;
	// If there is still more data to transfer, begin a new transfer
	midi_sendPacket(midiHandle);
	return;
}

void midi_rxUartHandler(MidiInterface* midiHandle, uint16_t size)
{
	// Store the newly read byte in the circular buffer
	for(uint16_t i=0; i<size; i++)
	{
		midi_ringBufferPut(&midiHandle->rxBuf, midiHandle->rxRawBuf[i]);
	}

	// Prepare to read the next bytes.
	// There is no delay or retry on failure: this runs inside the UART interrupt, where
	// HAL_Delay() can never return because the tick interrupt cannot run.
	midi_startUartRx(midiHandle);
	return;
}

void midi_errorUartHandler(MidiInterface* midiHandle)
{
	__HAL_UART_CLEAR_PEFLAG(midiHandle->uartHandle);
	__HAL_UART_CLEAR_OREFLAG(midiHandle->uartHandle);
	__HAL_UART_CLEAR_NEFLAG(midiHandle->uartHandle);
	__HAL_UART_CLEAR_FEFLAG(midiHandle->uartHandle);
	// Once the error has been handled, restart the MIDI interface
	midi_begin(midiHandle);
	return;
}


// ------------- Callback Assignment ------------ //
void midi_setHandleNoteOn(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  channel, uint8_t  note, uint8_t  velocity))
{
	midiHandle->mNoteOnCallback = fptr;
}

void midi_setHandleNoteOff(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  channel, uint8_t  note, uint8_t  velocity))
{
	midiHandle->mNoteOffCallback = fptr;
}

void midi_setHandleAfterTouchPoly(MidiInterface *midiHandle, void (*fptr)(void* midiHandle, uint8_t  channel, uint8_t  note, uint8_t  pressure))
{

}

void midi_setHandleControlChange(MidiInterface *midiHandle, void (*fptr)(void* midiHandle, uint8_t  channel, uint8_t  number, uint8_t  value))
{
	midiHandle->mControlChangeCallback = fptr;
}

void midi_setHandleSystemExclusive(MidiInterface *midiHandle, void (*fptr)(void* midiHandle, uint16_t size))
{
	midiHandle->mSystemExclusiveCallback = fptr;
}

void midi_setHandleProgramChange(MidiInterface *midiHandle, void (*fptr)(void* midiHandle, uint8_t  channel, uint8_t  number))
{
	midiHandle->mProgramChangeCallback = fptr;
}

void midi_setHandleAfterTouchchannel(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  Channel, uint8_t  pressure))
{
	midiHandle->mAfterTouchChannelCallback = fptr;
}

void midi_setHandlePitchBend(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  Channel, int bend))
{
	midiHandle->mPitchBendCallback = fptr;
}

void midi_setHandleTimeCodeQuarterFrame(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  data))
{
	midiHandle->mTimeCodeQuarterFrameCallback = fptr;
}

void midi_setHandleSongPosition(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint16_t beats))
{
	midiHandle->mSongPositionCallback = fptr;
}

void midi_setHandleSongSelect(MidiInterface* midiHandle, void (*fptr)(void* midiHandle, uint8_t  songnumber))
{
	midiHandle->mSongSelectCallback = fptr;
}

void midi_setHandleTuneRequest(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mTuneRequestCallback = fptr;
}

void midi_setHandleClock(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mClockCallback = fptr;
}

void midi_setHandleStart(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mStartCallback = fptr;
}

void midi_setHandleContinue(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mContinueCallback = fptr;
}

void midi_setHandleStop(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mStopCallback = fptr;
}

void midi_setHandleActiveSensing(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mActiveSensingCallback = fptr;
}

void midi_setHandleSystemReset(MidiInterface* midiHandle, void (*fptr)(void* midiHandle))
{
	midiHandle->mSystemResetCallback = fptr;
}


// ------------ Private Functions ------------ //
void midi_Send(	MidiInterface *midiHandle, MidiDataType type,
									MidiDataByte data1, MidiDataByte data2, MidiChannel channel)
{
	// Check for valid channel and data type
	if (channel >= MIDI_CHANNEL_OFF  || type < 0x80 || midiHandle == NULL)
	{
		return;
	}

	// Protection: remove MSBs on data
	data1 &= 0x7f;
	data2 &= 0x7f;

	// Merge the message type and channel into a single status byte
	MidiStatusByte status;
	if(channel == 0)
	{
		status = type;
	}
	else
	{
		status = midi_getStatus(type, channel);
	}

	// Find out how many date bytes need to be transfered for the given message type.
	// Only fixed length messages (0, 1 or 2 data bytes) are sent here. SysEx (-1) and invalid
	// status bytes (-2) are rejected: held in a uint8_t they became 255 and 254 data bytes.
	int numDataBytes = midi_numDataBytesForMessage(status);
	if(numDataBytes < 0 || numDataBytes > 2)
	{
		return;
	}
	uint8_t packet[3] = {status, data1, data2};
	uint16_t numBytes = numDataBytes + 1;

	uint32_t irqState = midi_enterCritical();
	// If a transmission is already in process, queue the data up in the txQueue
	if(midi_txBusy(midiHandle))
	{
		// Drop the message if the whole of it does not fit in the queue
		if((midiHandle->txQueueIndex + numBytes) <= MIDI_TX_QUEUE_SIZE)
		{
			memcpy(&midiHandle->txQueue[midiHandle->txQueueIndex], packet, numBytes);
			midiHandle->txQueueIndex += numBytes;
			midiHandle->txDataPending = TRUE;
		}
		midi_exitCritical(irqState);
		return;
	}

	// If no transmissions are currently taking place, load the data directly into the transmit buffer
	if(midiHandle->deviceType == UartMidi)
	{
		memcpy(midiHandle->txBuf, packet, numBytes);
		// Lock the buffer transfer state until the transmit complete callback
		midiHandle->txState = MidiBusy;
		if(HAL_UART_Transmit_IT(midiHandle->uartHandle, midiHandle->txBuf, numBytes) != HAL_OK)
		{
			// The transfer did not start, so no transmit complete callback will release the state
			midiHandle->txState = MidiReady;
		}
		midi_exitCritical(irqState);
		return;
	}
	midi_exitCritical(irqState);
#ifdef USE_USB_MIDI
	if(midiHandle->deviceType == UsbMidi)
	{
		tud_midi_stream_write(0, packet, numBytes);
	}
#endif

	//TODO: check handling for sysex
	// other messages
	return;
}

void midi_SendSysEx(	MidiInterface *midiHandle, uint8_t* data, uint16_t len, uint32_t sysExId)
{
	if(midiHandle == NULL)
	{
		return;
	}
	// Complete message: SysEx start, 3 ID bytes, the data, SysEx end
	uint32_t numBytes = (uint32_t)len + 5;
	// Check if the SysEx message is too long to fit into the transmit buffer or the queue
	if(numBytes > MIDI_TX_BUF_SIZE || numBytes > MIDI_TX_QUEUE_SIZE)
	{
		return;
	}

	uint32_t irqState = midi_enterCritical();
	// If a transmission is already in process, queue the data up in the txQueue.
	// If no transmissions are currently taking place, load the data directly into the transmit buffer.
	uint8_t queued = midi_txBusy(midiHandle);
	uint8_t *dest = midiHandle->txBuf;
	if(queued)
	{
		// Drop the message if the whole of it does not fit in the queue
		if((midiHandle->txQueueIndex + numBytes) > MIDI_TX_QUEUE_SIZE)
		{
			midi_exitCritical(irqState);
			return;
		}
		dest = &midiHandle->txQueue[midiHandle->txQueueIndex];
	}

	// Populate the SysEx structure for the message
	dest[0] = SystemExclusive;
	dest[1] = (sysExId >> 16) & 0xff;
	dest[2] = (sysExId >> 8) & 0xff;
	dest[3] = sysExId & 0xff;
	// Populate the message data
	for(uint16_t i=0; i<len; i++)
	{
		dest[i+4] = data[i];
	}
	dest[len+4] = SystemExclusiveEnd;

	if(queued)
	{
		midiHandle->txQueueIndex += numBytes;
		midiHandle->txDataPending = TRUE;
	}
	else if(midiHandle->deviceType == UartMidi)
	{
		// Lock the buffer transfer state until the transmit complete callback
		midiHandle->txState = MidiBusy;
		if(HAL_UART_Transmit_IT(midiHandle->uartHandle, midiHandle->txBuf, numBytes) != HAL_OK)
		{
			// The transfer did not start, so no transmit complete callback will release the state
			midiHandle->txState = MidiReady;
		}
	}
	midi_exitCritical(irqState);

	//TODO: check handling for sysex over USB
	return;
}

/**
  * @brief	Sends a complete SysEx message exactly as given (F0 ... F7). Used for thru.
  * @param	Interface, message bytes including F0 and F7, number of bytes
  */
void midi_SendSysExRaw(MidiInterface *midiHandle, const uint8_t *data, uint16_t len)
{
	if(midiHandle == NULL || data == NULL || len < 2 || len > MIDI_TX_BUF_SIZE || len > MIDI_TX_QUEUE_SIZE)
	{
		return;
	}
#ifdef USE_USB_MIDI
	if(midiHandle->deviceType == UsbMidi)
	{
		tud_midi_stream_write(0, data, len);
		return;
	}
#endif
	if(midiHandle->deviceType != UartMidi)
	{
		return;
	}

	uint32_t irqState = midi_enterCritical();
	if(midi_txBusy(midiHandle))
	{
		// Drop the message if the whole of it does not fit in the queue
		if((midiHandle->txQueueIndex + len) <= MIDI_TX_QUEUE_SIZE)
		{
			memcpy(&midiHandle->txQueue[midiHandle->txQueueIndex], data, len);
			midiHandle->txQueueIndex += len;
			midiHandle->txDataPending = TRUE;
		}
	}
	else
	{
		memcpy(midiHandle->txBuf, data, len);
		// Lock the buffer transfer state until the transmit complete callback
		midiHandle->txState = MidiBusy;
		if(HAL_UART_Transmit_IT(midiHandle->uartHandle, midiHandle->txBuf, len) != HAL_OK)
		{
			// The transfer did not start, so no transmit complete callback will release the state
			midiHandle->txState = MidiReady;
		}
	}
	midi_exitCritical(irqState);
}

/**
  * @brief 	Checks how many data bytes comprise of a message with a given status
  * @param 	Status code of the message
  * @retval Number of data bytes. -1 for sysex status, and -2 for invalid status
  */
int midi_numDataBytesForMessage(MidiStatusByte status)
{
	// Channel voice messages
	if((status & 0xf0) != 0xf0)
	{
		// Mask the upper nibble which stores the channel voice type
		MidiStatusByte chanStatus = status & 0xf0;
		switch(chanStatus)
		{
		case ProgramChange:
			return 1;
		case AfterTouchChannel:
			return 1;
		case 0:
			// Indicates an invalid MIDI message
			return -2;
		default:
			return 2;
		}
	}

	// System common & system real-time messages
	else
	{
		switch(status)
		{
		case TimeCodeQuarterFrame:
			return 1;
		case SongPosition:
			return 2;
		case SongSelect:
			return 1;
		case SystemExclusive:
			return -1;
		default:
			return 0;
		}
	}
}

void midi_sendPacket(MidiInterface* midiHandle)
{
	if(midiHandle == NULL)
	{
		return;
	}

	uint32_t irqState = midi_enterCritical();
	// Because this may be called even though there is no new queued data, check if new data is available.
	// Also check if a transmission is already in progress.
	// If it is, no action needs to be taken as the tx complete call back will start another transfer.
	if(midiHandle->txQueueIndex == 0 || midi_txBusy(midiHandle))
	{
		midi_exitCritical(irqState);
		return;
	}

	// Find out how many bytes exist in the txQueue
	uint16_t numBytes = midiHandle->txQueueIndex;
	if(numBytes > MIDI_TX_BUF_SIZE)
	{
		numBytes = MIDI_TX_BUF_SIZE;
	}
	// No transfer is taking place, so copy the queue into the txBuf and begin the transfer
	memcpy(midiHandle->txBuf, midiHandle->txQueue, numBytes);

	if(midiHandle->deviceType == UartMidi)
	{
		// The state stays busy until the transmit complete callback (midi_txUartHandler):
		// the UART sends from txBuf, so txBuf must not be reloaded before then.
		midiHandle->txState = MidiBusy;
		if(HAL_UART_Transmit_IT(midiHandle->uartHandle, midiHandle->txBuf, numBytes) == HAL_OK)
		{
			// Reset the buffer index to indicate that they are empty
			midiHandle->txQueueIndex = 0;
			midiHandle->txBufIndex = 0;
		}
		else
		{
			// The transfer did not start. Keep the queue so the next call can retry.
			midiHandle->txState = MidiReady;
		}
		midi_exitCritical(irqState);
		return;
	}

	// Reset the buffer index to indicate that they are empty
	midiHandle->txQueueIndex = 0;
	midiHandle->txBufIndex = 0;
	midi_exitCritical(irqState);
#ifdef USE_USB_MIDI
	if(midiHandle->deviceType == UsbMidi)
	{
		tud_midi_stream_write(0, midiHandle->txBuf, numBytes);
		midiHandle->txState = MidiReady;
	}
#endif
	return;
}

MidiDataType midi_getStatusType(uint8_t status)
{
	// Check if the status is a channel type message
	if((status & 0xf0) != 0xf0)
	{
		return status & 0xf0;
	}
	else
	{
		return status;
	}
}

/**
  * @brief System Clock Configuration
  * @param none
  * @retval None
  */
MidiStatusByte midi_getStatus(MidiDataType inType, MidiChannel inChannel)
{
	return (uint8_t)inType | ((inChannel) & 0x0f);
}

/*! \brief Encode System Exclusive messages.
 SysEx messages are encoded to guarantee transmission of data bytes higher than
 127 without breaking the MIDI protocol. Use this static method to convert the
 data you want to send.
 \param inData The data to encode.
 \param outSysEx The output buffer where to store the encoded message.
 \param inLength The length of the input buffer.
 \param inFlipHeaderBits True for Korg and other who store MSB in reverse order
 \return The length of the encoded output buffer.
 @see decodeSysEx
 Code inspired from Ruin & Wesen's SysEx encoder/decoder - http://ruinwesen.com
 */
unsigned encodeSysEx(const uint8_t* inData, uint8_t* outSysEx,
                     unsigned inLength, uint8_t inFlipHeaderBits)
{
	unsigned outLength  = 0;     // Num bytes in output array.
	uint8_t count          = 0;     // Num 7bytes in a block.
	outSysEx[0]         = 0;

	for (unsigned i = 0; i < inLength; ++i)
	{
		const uint8_t data = inData[i];
		const uint8_t msb  = data >> 7;
		const uint8_t body = data & 0x7f;

		outSysEx[0] |= (msb << (inFlipHeaderBits ? count : (6 - count)));
		outSysEx[1 + count] = body;

		if (count++ == 6)
		{
			outSysEx   += 8;
			outLength  += 8;
			outSysEx[0] = 0;
			count       = 0;
		}
	}
	return outLength + count + (count != 0 ? 1 : 0);
}

/*! \brief Decode System Exclusive messages.
 SysEx messages are encoded to guarantee transmission of data bytes higher than
 127 without breaking the MIDI protocol. Use this static method to reassemble
 your received message.
 \param inSysEx The SysEx data received from MIDI in.
 \param outData The output buffer where to store the decrypted message.
 \param inLength The length of the input buffer.
 \param inFlipHeaderBits True for Korg and other who store MSB in reverse order
 \return The length of the output buffer.
 @see encodeSysEx @see getSysExArrayLength
 Code inspired from Ruin & Wesen's SysEx encoder/decoder - http://ruinwesen.com
 */
unsigned decodeSysEx(const uint8_t* inSysEx, uint8_t* outData,
                     unsigned inLength, uint8_t inFlipHeaderBits)
{
	unsigned count  = 0;
	uint8_t msbStorage = 0;
	uint8_t byteIndex  = 0;

	for (unsigned i = 0; i < inLength; ++i)
	{
		if ((i % 8) == 0)
		{
			msbStorage = inSysEx[i];
			byteIndex  = 6;
		}
		else
		{
			const uint8_t body     = inSysEx[i];
			const uint8_t shift    = inFlipHeaderBits ? 6 - byteIndex : byteIndex;
			const uint8_t msb      = (uint8_t)(((msbStorage >> shift) & 1) << 7);
			byteIndex--;
			outData[count++] = msb | body;
		}
	}
	return count;
}

void midi_convertNoteNumberToText(uint8_t number, char* str)
{
	// First get the octave number (uses C3 = 60 convention)
	int octave = (number/12) - 2;
	// Then get the note name (C, D, E, etc...)
	uint8_t noteDegree = number % 12;
	switch(noteDegree)
	{
	case 0:
		sprintf(str,"C%d",octave);
		break;
	case 1:
		sprintf(str,"C#/Db%d",octave);
		break;
	case 2:
		sprintf(str,"D%d",octave);
		break;
	case 3:
		sprintf(str,"D#/Eb%d",octave);
		break;
	case 4:
		sprintf(str,"E%d",octave);
		break;
	case 5:
		sprintf(str,"F%d",octave);
		break;
	case 6:
		sprintf(str,"F#/Gb%d",octave);
		break;
	case 7:
		sprintf(str,"G%d",octave);
		break;
	case 8:
		sprintf(str,"G#/Ab%d",octave);
		break;
	case 9:
		sprintf(str,"A%d",octave);
		break;
	case 10:
		sprintf(str,"A#/Bb%d",octave);
		break;
	case 11:
		sprintf(str,"B%d",octave);
		break;
	}
}

uint8_t isChannelMessage(MidiDataType inType)
{
    return (inType == NoteOff           ||
            inType == NoteOn            ||
            inType == ControlChange     ||
            inType == AfterTouchPoly    ||
            inType == AfterTouchChannel ||
            inType == PitchBend         ||
            inType == ProgramChange);
}
