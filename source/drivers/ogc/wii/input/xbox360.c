#include <gccore.h>
#include <stdio.h>
#include <string.h>
#include <ogc/usb.h>
#include "xbox360.h"
#include "usbinput.h"

#define USB_CLASS_XBOX360 0xFF
#define XBOX360_VID 0x045e
#define XBOX360_PID 0x028e
// Wireless: the pad talks to a USB receiver, which is the device the Wii sees
#define XBOX360_RECEIVER_PID_MS    0x0719  // Microsoft Xbox 360 Wireless Receiver for Windows (and most clones)
#define XBOX360_RECEIVER_PID_OLD   0x0291  // older Microsoft / Xbox 360 wireless receiver
#define XBOX360_RECEIVER_PID_CLONE 0x02a9  // some third-party receivers
#define XBOX360_PRESENCE_FRAMES    120     // how often to ask the receiver if a pad is there, while none is
#define XBOX360_PRESENCE_TRIES     10      // unknown framing: stop asking after this many tries without any packet
#define XBOX360_DEBUG_FILE         "sd:/xbox360_debug.txt"
#define XBOX360_DEBUG_PACKETS      8
#define XBOX360_TRIGGER_THRESHOLD 128

static s32 deviceId = 0;
static u8 endpoint_in = 0x81;
static u8 endpoint_out = 0x01; // some controllers require 0x02 (updated below)
static u8 bConfigurationValue = 1;
static u8 player = 0;

// Written from the USB read callback, latched once per frame by XBOX360_ScanPads()
static volatile u32 reportButtons = 0;
static volatile s16 reportSticks[4] = { 0, 0, 0, 0 };  // raw [-32768, 32767]: lx, ly, rx, ry

static UsbInputButtons padButtons;
static s16 sticks[4] = { 0, 0, 0, 0 };  // -128..127: lx, ly, rx, ry
static bool xboxButtonDown = false;
static bool nextPlayer = false;

// Wireless receiver state
static bool isWireless = false;               // the attached device is a receiver, not a wired pad
static volatile bool padPresent = false;      // wired: always true once attached; wireless: set by the receiver's connect event
static volatile bool padJustConnected = false;// wireless: a pad just appeared, the LED needs setting (done from ScanPads)
static bool needPresenceRequest = false;
static int presenceCountdown = 0;
static int presenceTries = 0;
static volatile bool seenPacket = false;      // any packet at all has come in from the device

// Debug capture: first few distinct packets, written to the SD card by ScanPads()
static u8 dbgPkt[XBOX360_DEBUG_PACKETS][32];
static volatile s32 dbgLen[XBOX360_DEBUG_PACKETS];
static volatile int dbgCount = 0;
static int dbgFrames = 0;
static bool dbgWritten = false;
static u16 dbgPid = 0;

static bool isReceiverPid(u16 pid)
{
	return pid == XBOX360_RECEIVER_PID_MS || pid == XBOX360_RECEIVER_PID_OLD || pid == XBOX360_RECEIVER_PID_CLONE;
}

static bool isXBOX360(usb_device_entry dev)
{
	return dev.vid == XBOX360_VID && (dev.pid == XBOX360_PID || isReceiverPid(dev.pid));
}

static bool isXBOX360Gamepad(usb_devdesc devdesc)
{
	if (devdesc.idVendor != XBOX360_VID)
	{
		return false;
	}
	u8 ep = UsbInput_FirstEndpoint(&devdesc);
	if (devdesc.idProduct == XBOX360_PID)
	{
		return ep == endpoint_in;
	}
	// receiver: controller 1 is the first interface; its first endpoint is the interrupt IN
	return isReceiverPid(devdesc.idProduct) && ep != USBINPUT_NO_ENDPOINT && (ep & 0x80);
}

static void clearState(void)
{
	reportButtons = 0;
	for (int i = 0; i < 4; i++)
	{
		reportSticks[i] = 0;
		sticks[i] = 0;
	}
	UsbInputButtons_Clear(&padButtons);
	xboxButtonDown = false;
	nextPlayer = false;
}

static void onReport(const u8 *report, s32 length)
{
	seenPacket = true;

	// Keep the first few distinct packets for the debug file
	if (length > 0 && dbgCount < XBOX360_DEBUG_PACKETS)
	{
		s32 n = length > 32 ? 32 : length;
		bool same = dbgCount > 0 && dbgLen[dbgCount - 1] == length && report[0] == dbgPkt[dbgCount - 1][0] && report[1] == dbgPkt[dbgCount - 1][1];
		if (!same)
		{
			memcpy(dbgPkt[dbgCount], report, n);
			dbgLen[dbgCount] = length;
			dbgCount++;
		}
	}

	// The framing is detected from the packets themselves, not from the USB ID: some
	// receivers show up with the wired pad's ID (045e:028e) yet still wrap their reports.
	//   receiver connect event:   08 80 ... (connected) / 08 00 ... (disconnected), short
	//   receiver input:           00 01 xx xx <20 byte pad report>, 29 bytes in all
	//   wired pad / plain input:  00 14 <18 bytes>, 20 bytes in all
	if (length >= 2 && length < 20 && (report[0] & 0x08))
	{
		isWireless = true;
		bool connected = (report[1] & 0x80) != 0;
		if (connected && !padPresent)
		{
			padJustConnected = true;
		}
		if (!connected)
		{
			clearState();
		}
		padPresent = connected;
		return;
	}
	if (length >= 24 && report[0] == 0x00 && report[1] == 0x01)
	{
		isWireless = true;
		// A pad that was already connected before we started never sends the connect event
		if (!padPresent)
		{
			padPresent = true;
			padJustConnected = true;
		}
		report += 4;
		length -= 4;
	}
	else if (length != 20)
	{
		return;
	}
	else if (!padPresent)
	{
		padPresent = true;
	}

	// NOTE: The four startup messages have res = 3 and can be ignored

	// Button layout
	// A=3,10
	// B=3,20
	// X=3,40
	// Y=3,80
	// Up=2,01
	// Right=2,08
	// Left=2,04
	// Down=2,02
	// L=3,01
	// R=3,02
	// L2=4,FF ; analog trigger
	// R3=5,FF ; analog trigger
	// L3=2,40 ; left hat button
	// L3=2,80 ; right hat button
	// XBOX=3,04
	// Start=2,10
	// Back=2,20
	// LStickX=6/7,FF ; <low byte>,<high byte>
	// LStickY=8/9,FF
	// RStickX=10/11,FF
	// RStickY=12/13,FF

	// (wireless packets are padded: 29 bytes in all, so at least 20 are left after the 4 byte header)
	if (length >= 20)
	{
		u32 b = 0;
		b |= (report[2] & 0x01) ? XBOX360_BUTTON_UP    : 0;
		b |= (report[2] & 0x02) ? XBOX360_BUTTON_DOWN  : 0;
		b |= (report[2] & 0x04) ? XBOX360_BUTTON_LEFT  : 0;
		b |= (report[2] & 0x08) ? XBOX360_BUTTON_RIGHT : 0;
		b |= (report[2] & 0x10) ? XBOX360_BUTTON_START : 0;
		b |= (report[2] & 0x20) ? XBOX360_BUTTON_BACK  : 0;
		b |= (report[2] & 0x40) ? XBOX360_BUTTON_L3    : 0;
		b |= (report[2] & 0x80) ? XBOX360_BUTTON_R3    : 0;

		b |= (report[3] & 0x01) ? XBOX360_BUTTON_LB : 0;
		b |= (report[3] & 0x02) ? XBOX360_BUTTON_RB : 0;
		b |= (report[3] & 0x10) ? XBOX360_BUTTON_A  : 0;
		b |= (report[3] & 0x20) ? XBOX360_BUTTON_B  : 0;
		b |= (report[3] & 0x40) ? XBOX360_BUTTON_X  : 0;
		b |= (report[3] & 0x80) ? XBOX360_BUTTON_Y  : 0;

		// analog triggers, reported as buttons past a threshold
		b |= (report[4] > XBOX360_TRIGGER_THRESHOLD) ? XBOX360_BUTTON_LT : 0;
		b |= (report[5] > XBOX360_TRIGGER_THRESHOLD) ? XBOX360_BUTTON_RT : 0;

		reportButtons = b;

		// sticks stay analog: the caller turns them into directions where it wants that
		reportSticks[0] = (int16_t)((report[7]  << 8) | report[6]);
		reportSticks[1] = (int16_t)((report[9]  << 8) | report[8]);
		reportSticks[2] = (int16_t)((report[11] << 8) | report[10]);
		reportSticks[3] = (int16_t)((report[13] << 8) | report[12]);

		// XBOX button to switch to next player, once per press (on the rising edge)
		bool guideDown = (report[3] & 0x04) == 0x04;
		if (guideDown && !xboxButtonDown)
		{
			nextPlayer = true;
		}
		xboxButtonDown = guideDown;
	}
}

static u8 ATTRIBUTE_ALIGN(32) buf[32];
static UsbReader reader = { .buf = buf, .size = sizeof(buf), .onReport = &onReport };

static void turnOnLED()
{
	if (isWireless)
	{
		uint8_t ATTRIBUTE_ALIGN(32) wbuf[] = { 0x00, 0x00, 0x08, (uint8_t)(0x40 + 0x06 + player), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
		USB_WriteIntrMsg(deviceId, endpoint_out, sizeof(wbuf), wbuf);
		return;
	}
	uint8_t ATTRIBUTE_ALIGN(32) buf[] = { 0x01, 0x03, 0x06 + player };
	USB_WriteIntrMsg(deviceId, endpoint_out, sizeof(buf), buf);
}

// Makes the receiver re-send its connect events (it only does so on change, so a pad
// that connected before we started would otherwise stay invisible)
static void requestPresence()
{
	uint8_t ATTRIBUTE_ALIGN(32) buf[] = { 0x08, 0x00, 0x0F, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
	USB_WriteIntrMsg(deviceId, endpoint_out, sizeof(buf), buf);
}

static void increasePlayer()
{
	player++;
	if (player > 3)
	{
		player = 0;
	}
	turnOnLED();
}

void rumble(s32, u8 left, u8 right)
{
	if (isWireless)
	{
		uint8_t ATTRIBUTE_ALIGN(32) wbuf[] = { 0x00, 0x01, 0x0F, 0xC0, 0x00, left, right, 0x00, 0x00, 0x00, 0x00, 0x00 };
		USB_WriteIntrMsg(deviceId, endpoint_out, sizeof(wbuf), wbuf);
		return;
	}
	uint8_t ATTRIBUTE_ALIGN(32) buf[] = { 0x00, 0x08, 0x00, left, right, 0x00, 0x00, 0x00 };
	USB_WriteIntrMsg(deviceId, endpoint_out, sizeof(buf), buf);
}

static int removal_cb(int, void *usrdata)
{
	s32 fd = (s32) usrdata;
	if (fd == deviceId)
	{
		UsbReader_Stop(&reader);
		deviceId = 0;
		isWireless = false;
		padPresent = false;
		padJustConnected = false;
		needPresenceRequest = false;
		seenPacket = false;
		clearState();
		UsbInput_DeferClose(fd);
		UsbInput_Rescan();
	}
	return 1;
}

// adapted from RetroArch input/drivers_hid/wiiusb_hid.c#wiiusb_get_description()
void wiiusb_get_description(const usb_device_entry *, usb_devdesc *devdesc)
{
   unsigned char c;
   unsigned i, k;

   for (c = 0; c < devdesc->bNumConfigurations; c++)
   {
	  const usb_configurationdesc *config = &devdesc->configurations[c];

	  for (i = 0; i < (int)config->bNumInterfaces; i++)
	  {
		 const usb_interfacedesc *inter = &config->interfaces[i];

		 for (k = 0; k < (int)inter->bNumEndpoints; k++)
		 {
			const usb_endpointdesc *epdesc = &inter->endpoints[k];
			bool is_int = (epdesc->bmAttributes & 0x03)	 == USB_ENDPOINT_INTERRUPT;
			bool is_out = (epdesc->bEndpointAddress & 0x80) == USB_ENDPOINT_OUT;
			bool is_in  = (epdesc->bEndpointAddress & 0x80) == USB_ENDPOINT_IN;

			if (is_int)
			{
			   if (is_in)
			   {
				  //endpoint_in = epdesc->bEndpointAddress;
				  //endpoint_in_max_size = epdesc->wMaxPacketSize;
			   }
			   if (is_out)
			   {
				  endpoint_out = epdesc->bEndpointAddress;
				  //endpoint_out_max_size = epdesc->wMaxPacketSize;
			   }
			}
		 }
		 break;
	  }
   }
}

static UsbAttachResult attach(const usb_device_entry *dev_entry, u8 dev_count)
{
	bool replug = false;

	for (int i = 0; i < dev_count; ++i)
	{
		if (!isXBOX360(dev_entry[i]))
		{
			continue;
		}

		s32 fd;
		usb_devdesc devdesc;
		UsbOpenResult opened = UsbInput_OpenDevice(&dev_entry[i], &fd, &devdesc);
		replug |= (opened == USBINPUT_OPEN_NEEDS_REPLUG);
		if (opened != USBINPUT_OPEN_OK)
		{
			continue;
		}

		if (!isXBOX360Gamepad(devdesc) || USB_SetConfiguration(fd, bConfigurationValue) < 0)
		{
			UsbInput_Discard(&fd, &devdesc);
			continue;
		}

		deviceId = fd;
		dbgPid = devdesc.idProduct;
		isWireless = isReceiverPid(devdesc.idProduct);
		if (isWireless)
		{
			endpoint_in = UsbInput_FirstEndpoint(&devdesc);
		}
		seenPacket = false;
		presenceTries = 0;
		presenceCountdown = 0;
		dbgCount = 0;
		dbgFrames = 0;
		dbgWritten = false;
		wiiusb_get_description(&dev_entry[i], &devdesc);
		USB_FreeDescriptors(&devdesc);
		UsbReader_Bind(&reader, fd, endpoint_in);
		padPresent = !isWireless;   // a wired pad is there as soon as it is plugged in
		padJustConnected = false;
		if (!isWireless)
		{
			turnOnLED();
		}
		USB_DeviceRemovalNotifyAsync(fd, &removal_cb, (void*) fd);
		break;
	}

	return UsbInput_AttachResult(deviceId != 0, replug);
}

static bool matches(const usb_device_entry *dev)
{
	return isXBOX360(*dev);
}

static bool isAttached(void)
{
	return deviceId != 0;
}

const UsbInputDriver XBOX360_UsbDriver = { "XBOX360", &matches, &attach, &isAttached, NULL };

// Writes what the device really sends, once, to sd:/xbox360_debug.txt
static void writeDebugFile(void)
{
	if (dbgWritten)
	{
		return;
	}
	dbgFrames++;
	if (dbgCount < XBOX360_DEBUG_PACKETS && dbgFrames < 900)
	{
		return; // keep collecting: ~15 seconds
	}
	dbgWritten = true;

	FILE *f = fopen(XBOX360_DEBUG_FILE, "a");
	if (!f)
	{
		return;
	}
	fprintf(f, "--- xbox360 driver attached: pid=%04x endpoint_in=%02x endpoint_out=%02x wireless=%d padPresent=%d seenPacket=%d presenceTries=%d\n",
		dbgPid, endpoint_in, endpoint_out, isWireless, padPresent, seenPacket, presenceTries);
	for (int i = 0; i < dbgCount; i++)
	{
		fprintf(f, "packet %d len=%d:", i, (int) dbgLen[i]);
		int n = dbgLen[i] > 32 ? 32 : dbgLen[i];
		for (int j = 0; j < n; j++)
		{
			fprintf(f, " %02x", dbgPkt[i][j]);
		}
		fprintf(f, "\n");
	}
	if (dbgCount == 0)
	{
		fprintf(f, "no packets received\n");
	}
	fclose(f);
}

void XBOX360_ScanPads(void)
{
	if (deviceId == 0)
	{
		return;
	}

	// player switching is applied here, once per frame, not from ButtonsHeld()
	// (which is called once per channel and would change player mid-frame)
	if (nextPlayer)
	{
		nextPlayer = false;
		increasePlayer();
	}

	UsbReader_Start(&reader);

	// Wireless receiver: set the LED when a pad appears, and keep asking the receiver
	// whether one is there until it is. For a device that has not sent anything yet
	// (framing unknown) ask a few times too: a wired pad ignores the request.
	bool wantPresence = isWireless ? !padPresent : (!seenPacket && presenceTries < XBOX360_PRESENCE_TRIES);
	if (padJustConnected)
	{
		padJustConnected = false;
		turnOnLED();
	}
	else if (wantPresence && --presenceCountdown <= 0)
	{
		presenceCountdown = XBOX360_PRESENCE_FRAMES;
		presenceTries++;
		requestPresence();
	}

	writeDebugFile();

	UsbInputButtons_Latch(&padButtons, reportButtons);

	// raw 16-bit to -128..127, the same range as the other pads
	for (int i = 0; i < 4; i++)
	{
		sticks[i] = reportSticks[i] >> 8;
	}
}

u32 XBOX360_ButtonsHeld(int chan)
{
	return XBOX360_Connected(chan) ? padButtons.held : 0;
}

u32 XBOX360_ButtonsDown(int chan)
{
	return XBOX360_Connected(chan) ? padButtons.down : 0;
}

u32 XBOX360_ButtonsUp(int chan)
{
	return XBOX360_Connected(chan) ? padButtons.up : 0;
}

s16 XBOX360_lStickX(int chan) { return XBOX360_Connected(chan) ? sticks[0] : 0; }
s16 XBOX360_lStickY(int chan) { return XBOX360_Connected(chan) ? sticks[1] : 0; }
s16 XBOX360_rStickX(int chan) { return XBOX360_Connected(chan) ? sticks[2] : 0; }
s16 XBOX360_rStickY(int chan) { return XBOX360_Connected(chan) ? sticks[3] : 0; }

bool XBOX360_Connected(int chan)
{
	return deviceId != 0 && padPresent && chan == player;
}
