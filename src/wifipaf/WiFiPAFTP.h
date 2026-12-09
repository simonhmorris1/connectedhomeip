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

/**
 *    @file
 *      This file defines types and an object for the chip over
 *      WiFiPAF (CHIPoPAF) links.
 *
 */

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <lib/core/CHIPError.h>
#include <system/SystemPacketBuffer.h>

namespace chip {
namespace WiFiPAF {

inline constexpr size_t kTransferProtocolHeaderFlagsSize = 1; // Size in bytes of encoded PAFTP fragment header flag bits
inline constexpr size_t kTransferProtocolMgmtOpSize      = 1; // Size of bytes of encoded PAFTP management OpCode
inline constexpr size_t kTransferProtocolSequenceNumSize = 1; // Size in bytes of encoded PAFTP sequence number
inline constexpr size_t kTransferProtocolAckSize         = 1; // Size in bytes of encoded PAFTP fragment acknowledgement number
inline constexpr size_t kTransferProtocolMsgLenSize      = 2; // Size in byte of encoded PAFTP total fragmented message length

constexpr size_t kTransferProtocolMaxHeaderSize =
    kTransferProtocolHeaderFlagsSize + kTransferProtocolAckSize + kTransferProtocolSequenceNumSize + kTransferProtocolMsgLenSize;
constexpr size_t kTransferProtocolMidFragmentMaxHeaderSize =
    kTransferProtocolHeaderFlagsSize + kTransferProtocolAckSize + kTransferProtocolSequenceNumSize;
constexpr size_t kTransferProtocolStandaloneAckHeaderSize =
    kTransferProtocolHeaderFlagsSize + kTransferProtocolAckSize + kTransferProtocolSequenceNumSize;

using ::chip::System::PacketBufferHandle;

typedef uint8_t SequenceNumber_t;

typedef enum
{
    kType_Data    = 0, // Default 0 for data
    kType_Control = 1,
} PacketType_t; // PAFTP packet types
#define CHIP_PAFTP_RXHIST_SIZE 8u

inline SequenceNumber_t IncSeqNum(SequenceNumber_t & a_seq_num)
{
    return static_cast<SequenceNumber_t>(0xff & ((a_seq_num) + 1));
}

/*
    Offset from "tgtSeqNum" to "baseSeqNum"
*/
SequenceNumber_t OffsetSeqNum(SequenceNumber_t & tgtSeqNum, SequenceNumber_t & baseSeqNum);

class WiFiPAFTP // PAFTP Engine
{
    friend class TestWiFiPAFLayer;

public:
    typedef enum
    {
        kState_Idle       = 0,
        kState_InProgress = 1,
        kState_Complete   = 2,
        kState_Error      = 3
    } State_t; // [READ-ONLY] Current state

    // Masks for PAFTP fragment header flag bits.
    enum class HeaderFlags : uint8_t
    {
        kStartMessage     = 0x01,
        kContinueMessage  = 0x02,
        kEndMessage       = 0x04,
        kFragmentAck      = 0x08,
        kManagementOpcode = 0x20,
        kHankshake        = 0x40,
    };

    static const uint16_t sDefaultFragmentSize;
    static const uint16_t sMaxFragmentSize;
    static const uint16_t sMinFragmentSize;

    /// How a received Ack Number relates to the packets this peer has sent.
    enum class AckClass : uint8_t
    {
        kValid,   ///< Acknowledges one or more unacknowledged packets.
        kStale,   ///< Version 5: precedes the oldest unacknowledged packet by 1 to the window size; ignored.
        kInvalid, ///< Neither; the session closes.
    };

    // Public functions:
    CHIP_ERROR Init(void * an_app_state, bool expect_first_ack);

    /// Sets the negotiated PAFTP protocol version. Version 4 behaviour is the default.
    void SetProtocolVersion(uint8_t version) { mProtoVersion = version; }
    uint8_t GetProtocolVersion() const { return mProtoVersion; }
    /// True when version 5 rules apply (version 5, and the prototype's version 6).
    bool IsV5() const { return mProtoVersion >= 5; }
    /// True for the prototype's version 6: unnumbered stand-alone acks.
    bool IsFreeAck() const { return mProtoVersion == 6; }
    /// Version 5: true once a packet bearing or implying a sequence number has been received in order,
    /// from when on every new packet carries the Ack Number field.
    bool HasRxInOrder() const { return mHasRxInOrder; }
    /// The Ack Number a packet sent now carries in version 5: the last sequence number received in order.
    SequenceNumber_t GetLastRxInOrderSeqNum() const { return static_cast<SequenceNumber_t>(mRxNextSeqNum - 1); }
    /// Records that the pending acknowledgement has been sent, as part of a retransmitted packet.
    void RecordAckSent() { mRxOldestUnackedSeqNum = mRxNewestUnackedSeqNum = mRxNextSeqNum; }

    /// Classifies a received Ack Number against the packets sent. @p windowSize is the negotiated maximum window size.
    AckClass ClassifyAck(SequenceNumber_t ack_num, SequenceNumber_t windowSize) const;
    /// Applies a valid ack. Version 5 applies acks here, before the packet's sequence number is classified.
    CHIP_ERROR ApplyAck(SequenceNumber_t ack_num) { return HandleAckReceived(ack_num); }
    /// Oldest sequence number sent and not yet acknowledged; meaningful only while ExpectingAck().
    SequenceNumber_t GetOldestUnackedSentSequenceNumber() const { return mTxOldestUnackedSeqNum; }
    SequenceNumber_t GetTxNextSeqNum() const { return mTxNextSeqNum; }

    inline void SetTxFragmentSize(uint16_t size) { mTxFragmentSize = std::clamp(size, sMinFragmentSize, sMaxFragmentSize); }
    inline void SetRxFragmentSize(uint16_t size) { mRxFragmentSize = std::clamp(size, sMinFragmentSize, sMaxFragmentSize); }

    uint16_t GetRxFragmentSize() const { return mRxFragmentSize; }
    uint16_t GetTxFragmentSize() const { return mTxFragmentSize; }

    SequenceNumber_t GetAndIncrementNextTxSeqNum();
    SequenceNumber_t GetAndRecordRxAckSeqNum();
    inline SequenceNumber_t GetRxNextSeqNum() const { return mRxNextSeqNum; }

    inline SequenceNumber_t GetLastReceivedSequenceNumber() const { return mRxNewestUnackedSeqNum; }
    inline SequenceNumber_t GetNewestUnackedSentSequenceNumber() const { return mTxNewestUnackedSeqNum; }

    inline bool ExpectingAck() const { return mExpectingAck; }

    inline State_t RxState() { return mRxState; }
    inline State_t TxState() { return mTxState; }

    bool HasUnackedData() const;

    CHIP_ERROR HandleCharacteristicReceived(System::PacketBufferHandle && data, SequenceNumber_t & receivedAck,
                                            bool & didReceiveAck);
    bool HandleCharacteristicSend(System::PacketBufferHandle data, bool send_ack);
    CHIP_ERROR EncodeStandAloneAck(const PacketBufferHandle & data);

    PacketBufferHandle TakeRxPacket();
    PacketBufferHandle BorrowRxPacket() { return mRxBuf.Retain(); }
    void ClearRxPacket() { (void) TakeRxPacket(); }
    PacketBufferHandle TakeTxPacket();
    PacketBufferHandle BorrowTxPacket() { return mTxBuf.Retain(); }
    void ClearTxPacket() { (void) TakeTxPacket(); }

    void LogState() const;
    void LogStateDebug() const;

protected:
    State_t mRxState;
    uint16_t mRxLength;
    void * mAppState;
    System::PacketBufferHandle mRxBuf;
    SequenceNumber_t mRxNextSeqNum;
    SequenceNumber_t mRxNewestUnackedSeqNum;
    SequenceNumber_t mRxOldestUnackedSeqNum;
    uint16_t mRxFragmentSize;
    SequenceNumber_t mRxSeqHist[CHIP_PAFTP_RXHIST_SIZE];
    uint8_t mRxSeqHistId;

    State_t mTxState;
    uint16_t mTxLength;
    System::PacketBufferHandle mTxBuf;
    SequenceNumber_t mTxNextSeqNum;
    SequenceNumber_t mTxNewestUnackedSeqNum;
    SequenceNumber_t mTxOldestUnackedSeqNum;
    bool mExpectingAck;
    uint16_t mTxFragmentSize;

    uint8_t mProtoVersion = 4;
    bool mHasRxInOrder    = false;

    uint16_t mRxCharCount;
    uint16_t mRxPacketCount;
    uint16_t mTxCharCount;
    uint16_t mTxPacketCount;

    // Private functions:
    bool IsValidAck(SequenceNumber_t ack_num) const;
    CHIP_ERROR HandleAckReceived(SequenceNumber_t ack_num);
    // The Ack Number to put in a packet being sent; records the pending acknowledgement as sent.
    SequenceNumber_t TakeAckValue();
};

} /* namespace WiFiPAF */
} /* namespace chip */
