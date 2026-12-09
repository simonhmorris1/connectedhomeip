/*
 *
 *    Copyright (c) 2025 Project CHIP Authors
 *
 *    Licensed under the Apache License, Version 2.0 (the "License");
 *    you may not use this file except in compliance with the License.
 *    You may obtain a copy of the License at
 *
 *        http://www.apache.org/licenses/LICENSE-2.0
 *
 *    Unless required by applicable law or agreed to in writing, software
 *    distributed under the License is distributed on an "AS IS" BASIS,
 *    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *    See the License for the specific language governing permissions and
 *    limitations under the License.
 */

#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>

#include <pw_unit_test/framework.h>

#include <lib/core/CHIPError.h>
#include <lib/core/StringBuilderAdapters.h>
#include <lib/support/CHIPMem.h>
#include <lib/support/Span.h>
#include <lib/support/TypeTraits.h>
#include <lib/support/logging/CHIPLogging.h>
#include <lib/support/tests/ExtraPwTestMacros.h>
#include <platform/CHIPDeviceLayer.h>
#include <system/SystemLayer.h>
#include <system/SystemPacketBuffer.h>

#include <wifipaf/WiFiPAFTP.h>

namespace chip {
namespace WiFiPAF {

class TestWiFiPAFTP : public WiFiPAFTP, public ::testing::Test
{
public:
    static void SetUpTestSuite()
    {
        ASSERT_EQ(chip::Platform::MemoryInit(), CHIP_NO_ERROR);
        ASSERT_EQ(DeviceLayer::SystemLayer().Init(), CHIP_NO_ERROR);
    }

    static void TearDownTestSuite()
    {
        DeviceLayer::SystemLayer().Shutdown();
        chip::Platform::MemoryShutdown();
    }

    void SetUp() override { ASSERT_EQ(Init(nullptr, false), CHIP_NO_ERROR); }

    void TearDown() override {}
};

TEST_F(TestWiFiPAFTP, CheckLogState)
{
    LogState();
    TakeTxPacket();
    TakeRxPacket();

    PacketBufferHandle AckToSend = System::PacketBufferHandle::New(kTransferProtocolStandaloneAckHeaderSize);
    EXPECT_EQ(EncodeStandAloneAck(AckToSend), CHIP_NO_ERROR);

    EXPECT_NE(GetAndIncrementNextTxSeqNum(), 0);
    EXPECT_NE(GetAndRecordRxAckSeqNum(), 0);
    HasUnackedData();

    uint16_t FragSize = 300;
    SetTxFragmentSize(FragSize);
    SetRxFragmentSize(FragSize);
    EXPECT_EQ(GetTxFragmentSize(), FragSize);
    EXPECT_EQ(GetRxFragmentSize(), FragSize);

    EXPECT_NE(GetRxNextSeqNum(), 0);
    EXPECT_NE(GetLastReceivedSequenceNumber(), 0);
    EXPECT_NE(GetNewestUnackedSentSequenceNumber(), 0);
    EXPECT_EQ(ExpectingAck(), true);
    ClearRxPacket();
    ClearTxPacket();
}

TEST_F(TestWiFiPAFTP, CheckSendSingle)
{
    constexpr size_t kShortPacketLength = 100;
    auto buf                            = System::PacketBufferHandle::New(kShortPacketLength);
    buf->SetDataLength(kShortPacketLength);
    memset(buf->Start(), 0, buf->DataLength());
    mRxNextSeqNum = 1;
    EXPECT_TRUE(HandleCharacteristicSend(buf.Retain(), true));
    EXPECT_EQ(TxState(), kState_Complete);
    TakeTxPacket();
    EXPECT_EQ(TxState(), kState_Idle);
}

TEST_F(TestWiFiPAFTP, CheckSendMultiple)
{
    constexpr size_t kLongPacketLength = 500;
    auto buf                           = System::PacketBufferHandle::New(kLongPacketLength);
    ASSERT_FALSE(buf.IsNull());
    buf->SetDataLength(kLongPacketLength);
    memset(buf->Start(), 0, buf->DataLength());
    EXPECT_TRUE(HandleCharacteristicSend(buf.Retain(), false));

    EXPECT_EQ(TxState(), kState_InProgress);
    EXPECT_TRUE(HandleCharacteristicSend(nullptr, false));
    EXPECT_EQ(TxState(), kState_Complete);
    TakeTxPacket();
    EXPECT_EQ(TxState(), kState_Idle);
}

TEST_F(TestWiFiPAFTP, CheckRecv)
{
    SequenceNumber_t receivedAck = 0;
    bool didReceiveAck           = false;

    // Receive a packet
    constexpr uint8_t packetData0[] = {
        to_underlying(HeaderFlags::kStartMessage) | to_underlying(HeaderFlags::kEndMessage),
        0x01,
        0x01,
        0x00,
        0xff, // payload
    };

    auto packet0 = System::PacketBufferHandle::NewWithData(packetData0, sizeof(packetData0));
    EXPECT_EQ(packet0->DataLength(), static_cast<size_t>(5));

    receivedAck   = 0;
    didReceiveAck = false;
    EXPECT_EQ(HandleCharacteristicReceived(std::move(packet0), receivedAck, didReceiveAck), CHIP_NO_ERROR);
    EXPECT_EQ(RxState(), kState_Complete);
    TakeRxPacket();
    EXPECT_EQ(RxState(), kState_Idle);
}

TEST_F(TestWiFiPAFTP, CheckAckRecv)
{
    constexpr uint8_t packetData0[] = {
        to_underlying(HeaderFlags::kStartMessage) | to_underlying(HeaderFlags::kEndMessage) |
            to_underlying(HeaderFlags::kFragmentAck),
        0x01,
        0x01,
        0x00,
        0x00, // payload
    };

    auto packet0 = System::PacketBufferHandle::NewWithData(packetData0, sizeof(packetData0));

    EXPECT_EQ(packet0->DataLength(), static_cast<size_t>(5));

    SequenceNumber_t receivedAck = 0;
    bool didReceiveAck           = true;
    mExpectingAck                = true;
    EXPECT_EQ(HandleCharacteristicReceived(std::move(packet0), receivedAck, didReceiveAck), CHIP_NO_ERROR);
    EXPECT_EQ(RxState(), kState_Idle);
}

TEST_F(TestWiFiPAFTP, CheckErrorRecv)
{
    SequenceNumber_t receivedAck = 0;
    bool didReceiveAck           = false;

    // Null-buffer
    auto nullbuf = System::PacketBufferHandle::New(0);
    EXPECT_NE(HandleCharacteristicReceived(std::move(nullbuf), receivedAck, didReceiveAck), CHIP_NO_ERROR);

    // Reveived Invalid packet
    constexpr uint8_t packetData_invalid_ack[] = {
        to_underlying(HeaderFlags::kFragmentAck) | to_underlying(HeaderFlags::kEndMessage),
        0xf0,
        0x01,
        0x00,
        0xff, // payload
    };
    auto packet_invalid_ack = System::PacketBufferHandle::NewWithData(packetData_invalid_ack, sizeof(packetData_invalid_ack));
    EXPECT_EQ(HandleCharacteristicReceived(std::move(packet_invalid_ack), receivedAck, didReceiveAck), CHIP_NO_ERROR);
}

TEST_F(TestWiFiPAFTP, EnforcesMinFragmentSize)
{
    const uint16_t belowMinFragmentSize = static_cast<uint16_t>(WiFiPAFTP::sMinFragmentSize - 1);
    const uint16_t aboveMinFragmentSize = static_cast<uint16_t>(WiFiPAFTP::sMinFragmentSize + 4);
    const uint16_t aboveMaxFragmentSize = static_cast<uint16_t>(WiFiPAFTP::sMaxFragmentSize + 3);

    EXPECT_EQ(GetTxFragmentSize(), WiFiPAFTP::sDefaultFragmentSize);
    EXPECT_EQ(GetRxFragmentSize(), WiFiPAFTP::sDefaultFragmentSize);

    SetTxFragmentSize(belowMinFragmentSize);
    SetRxFragmentSize(belowMinFragmentSize);

    EXPECT_EQ(GetTxFragmentSize(), WiFiPAFTP::sMinFragmentSize);
    EXPECT_EQ(GetRxFragmentSize(), WiFiPAFTP::sMinFragmentSize);

    SetTxFragmentSize(aboveMinFragmentSize);
    SetRxFragmentSize(aboveMinFragmentSize);

    EXPECT_EQ(GetTxFragmentSize(), aboveMinFragmentSize);
    EXPECT_EQ(GetRxFragmentSize(), aboveMinFragmentSize);

    SetTxFragmentSize(aboveMaxFragmentSize);
    SetRxFragmentSize(aboveMaxFragmentSize);

    EXPECT_EQ(GetTxFragmentSize(), WiFiPAFTP::sMaxFragmentSize);
    EXPECT_EQ(GetRxFragmentSize(), WiFiPAFTP::sMaxFragmentSize);
}

// Init() must reset the Rx sequence-history ring index. HandleCharacteristicReceived() uses it to index
// mRxSeqHist[] on every received fragment, so a stale/uninitialized value (e.g. a non-zeroed engine) would
// write out of bounds. Seed it out of range, re-init, and confirm it lands back inside the array.
TEST_F(TestWiFiPAFTP, InitResetsRxSeqHistoryIndex)
{
    mRxSeqHistId = static_cast<uint8_t>(CHIP_PAFTP_RXHIST_SIZE + 100);
    ASSERT_EQ(Init(nullptr, false), CHIP_NO_ERROR);
    EXPECT_LT(mRxSeqHistId, CHIP_PAFTP_RXHIST_SIZE);

    // Exercise the indexed write in HandleCharacteristicReceived; in bounds now, ASan would catch otherwise.
    const uint8_t frag[] = { 0x00, 0x00 };
    auto buf             = System::PacketBufferHandle::NewWithData(frag, sizeof(frag));
    ASSERT_FALSE(buf.IsNull());
    SequenceNumber_t receivedAck = 0;
    bool didReceiveAck           = false;
    EXPECT_EQ(HandleCharacteristicReceived(std::move(buf), receivedAck, didReceiveAck), CHIP_NO_ERROR);
}

// Version 5 (spec PR #13765, Packet Acknowledgements): an ack 1 to the window size behind the oldest unacknowledged
// packet (the next to send when all are acknowledged) is stale and ignored; any other ack outside the unacknowledged
// range is invalid and closes the session.
TEST_F(TestWiFiPAFTP, ClassifyAckV5)
{
    constexpr SequenceNumber_t kWindow = 6;
    SetProtocolVersion(5);
    for (int i = 0; i < 4; i++)
    {
        GetAndIncrementNextTxSeqNum(); // sends 0, 1, 2, 3
    }
    EXPECT_EQ(ClassifyAck(2, kWindow), AckClass::kValid);
    EXPECT_SUCCESS(ApplyAck(1)); // oldest unacknowledged is now 2
    EXPECT_EQ(ClassifyAck(1, kWindow), AckClass::kStale);
    EXPECT_EQ(ClassifyAck(0, kWindow), AckClass::kStale);
    EXPECT_EQ(ClassifyAck(252, kWindow), AckClass::kStale);   // 6 behind 2, modulo 256
    EXPECT_EQ(ClassifyAck(251, kWindow), AckClass::kInvalid); // 7 behind
    EXPECT_EQ(ClassifyAck(4, kWindow), AckClass::kInvalid);   // never sent

    EXPECT_SUCCESS(ApplyAck(3)); // all acknowledged: the reference is the next to send, 4
    EXPECT_FALSE(ExpectingAck());
    EXPECT_EQ(ClassifyAck(3, kWindow), AckClass::kStale);
    EXPECT_EQ(ClassifyAck(4, kWindow), AckClass::kInvalid);
}

// Version 5: once anything has been received in order (a Commissioner's handshake response implies sequence 0),
// every new packet carries the Ack Number field, set to the last sequence number received in order.
TEST_F(TestWiFiPAFTP, AckFieldOnEveryV5Packet)
{
    SetProtocolVersion(5);
    ASSERT_TRUE(HasRxInOrder());
    PacketBufferHandle msg = System::PacketBufferHandle::New(32);
    ASSERT_FALSE(msg.IsNull());
    msg->SetDataLength(10);
    ASSERT_TRUE(HandleCharacteristicSend(std::move(msg), false));
    PacketBufferHandle sent = BorrowTxPacket();
    BitFlags<HeaderFlags> flags(sent->Start()[0]);
    EXPECT_TRUE(flags.Has(HeaderFlags::kFragmentAck));
    EXPECT_EQ(sent->Start()[1], 0); // ack = 0, the handshake response
    EXPECT_EQ(sent->Start()[2], 0); // seq = 0
}

TEST_F(TestWiFiPAFTP, NoAckFieldOnV4PacketWithoutPendingAck)
{
    PacketBufferHandle msg = System::PacketBufferHandle::New(32);
    ASSERT_FALSE(msg.IsNull());
    msg->SetDataLength(10);
    ASSERT_TRUE(HandleCharacteristicSend(std::move(msg), false));
    BitFlags<HeaderFlags> flags(BorrowTxPacket()->Start()[0]);
    EXPECT_FALSE(flags.Has(HeaderFlags::kFragmentAck));
}

// Version 5: the endpoint applies acks; the engine keeps the payload of an in-order packet whatever its ack says.
// In version 4 an ack outside the unacknowledged range drops the payload (WiFiPAFTP::HandleCharacteristicReceived).
TEST_F(TestWiFiPAFTP, V5KeepsPayloadOfPacketWithOldAck)
{
    SetProtocolVersion(5);
    const uint8_t frame[] = {
        static_cast<uint8_t>(to_underlying(HeaderFlags::kStartMessage) | to_underlying(HeaderFlags::kEndMessage) |
                             to_underlying(HeaderFlags::kFragmentAck)),
        200, // ack: nothing was sent, so not a valid ack
        1,   // seq: the next expected (a Commissioner expects 1 after the handshake response)
        2,
        0, // message length 2
        0xAA,
        0xBB, // payload
    };
    PacketBufferHandle rx = System::PacketBufferHandle::NewWithData(frame, sizeof(frame));
    ASSERT_FALSE(rx.IsNull());
    SequenceNumber_t ack = 0;
    bool didReceiveAck   = false;
    EXPECT_SUCCESS(HandleCharacteristicReceived(std::move(rx), ack, didReceiveAck));
    EXPECT_TRUE(didReceiveAck);
    EXPECT_EQ(RxState(), kState_Complete);
    EXPECT_EQ(GetRxNextSeqNum(), 2);
}
}; // namespace WiFiPAF
}; // namespace chip
