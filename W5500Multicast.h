#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <IPAddress.h>

// Low-level W5500 register access for enabling multicast reception.
// The W5500 blocks ALL multicast frames by default (MC bit in Mode Register).
// These helpers clear that bit so SSDP multicast (239.255.255.250) reaches
// the UDP listener, and log the state for diagnostics.

// W5500 common register offsets
static const uint16_t W5500_REG_MR = 0x0000;        // Mode Register

// MR register bits
static const uint8_t W5500_MR_MC = 0x02;            // Multicast Blocking (1 = block, 0 = allow)
static const uint8_t W5500_MR_MF = 0x10;            // MAC Filter Enable (1 = enable imperfect multicast filtering)

// W5500 SPI control bytes (RWB + OM): variable-length data mode
static const uint8_t W5500_SPI_READ = 0x00;
static const uint8_t W5500_SPI_WRITE = 0x04;        // RWB=1, OM=00 (VDM)

// W5500 SPI CS pin — must match ETH_SPI_CS_PIN in the main sketch
extern const int g_w5500CsPin;

// W5500 SPI settings: mode 0, MSB first, up to 80MHz (use conservative 8MHz)
static SPISettings w5500SpiSettings(8000000, MSBFIRST, SPI_MODE0);

static void w5500Write(uint16_t addr, uint8_t value) {
	SPI.beginTransaction(w5500SpiSettings);
	digitalWrite(g_w5500CsPin, LOW);
	SPI.transfer(addr >> 8);
	SPI.transfer(addr & 0xFF);
	SPI.transfer(W5500_SPI_WRITE);
	SPI.transfer(value);
	digitalWrite(g_w5500CsPin, HIGH);
	SPI.endTransaction();
}

static uint8_t w5500Read(uint16_t addr) {
	SPI.beginTransaction(w5500SpiSettings);
	digitalWrite(g_w5500CsPin, LOW);
	SPI.transfer(addr >> 8);
	SPI.transfer(addr & 0xFF);
	SPI.transfer(W5500_SPI_READ);
	const uint8_t value = SPI.transfer(0x00);
	digitalWrite(g_w5500CsPin, HIGH);
	SPI.endTransaction();
	return value;
}

// Convert a multicast IP address to its multicast MAC address (for logging).
// E.g., 239.255.255.250 -> 01:00:5e:7f:ff:fa
static void multicastMacFromIp(const IPAddress& ip, uint8_t mac[6]) {
	mac[0] = 0x01;
	mac[1] = 0x00;
	mac[2] = 0x5E;
	mac[3] = ip[1] & 0x7F;
	mac[4] = ip[2];
	mac[5] = ip[3];
}

// Enable multicast reception on the W5500.
// Call this after ETH.begin() and after the W5500 has acquired a link.
//
// The W5500 blocks ALL multicast frames by default via the MC bit in the
// Mode Register (MR). Clearing MC makes the chip accept multicast frames.
// We deliberately do NOT set the MF (MAC filter) bit: the MF hash table is
// only programmable in MACRAW socket mode and enabling MF without a correct
// hash table would silently drop the SSDP group we want to receive.
static void w5500JoinMulticastGroup(const IPAddress& groupIp) {
	// Convert multicast IP to multicast MAC for logging
	uint8_t mcastMac[6];
	multicastMacFromIp(groupIp, mcastMac);

	Serial.printf("W5500: Multicast MAC for %s = %02X:%02X:%02X:%02X:%02X:%02X\n",
		groupIp.toString().c_str(),
		mcastMac[0], mcastMac[1], mcastMac[2],
		mcastMac[3], mcastMac[4], mcastMac[5]);

	uint8_t mr = w5500Read(W5500_REG_MR);
	Serial.printf("W5500: MR before = 0x%02X\n", mr);

	// Clear the multicast blocking bit -> accept ALL multicast frames.
	// We intentionally do NOT set MF (MAC filter): the W5500's multicast hash
	// table is only programmable in MACRAW socket mode, and enabling MF without
	// a programmed hash table would silently drop the SSDP group.
	mr &= ~W5500_MR_MC;
	mr &= ~W5500_MR_MF;
	w5500Write(W5500_REG_MR, mr);

	// Verify
	mr = w5500Read(W5500_REG_MR);
	Serial.printf("W5500: MR after = 0x%02X\n", mr);

	if (mr & W5500_MR_MC) {
		Serial.println("W5500: WARNING - multicast still blocked!");
	} else {
		Serial.println("W5500: Multicast reception enabled (MC cleared)");
	}
}

// One-call setup: enable multicast reception on the W5500 for SSDP discovery.
// Call after Ethernet link is up and IP is assigned.
//
// Note on IGMP: sending a proper IGMP v2 membership report requires raw
// MACRAW socket access, which would conflict with the Arduino Ethernet
// library's socket management. Instead, the periodic SSDP NOTIFY multicast
// announcements (sent right after this setup) prime the switch's multicast
// forwarding table for our port on most unmanaged switches. On switches
// with strict IGMP snooping, multicast forwarding to this port depends on
// the switch's "multicast flooding" behavior for unknown groups.
static void w5500EnableSsdpMulticast(const IPAddress& ssdpGroupIp, const IPAddress& localIp) {
	(void)localIp;
	Serial.println("W5500: Enabling SSDP multicast on Ethernet...");
	w5500JoinMulticastGroup(ssdpGroupIp);
	Serial.println("W5500: SSDP multicast setup complete (NOTIFY announcements will prime switch)");
}
