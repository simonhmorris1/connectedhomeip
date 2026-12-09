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
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <pw_unit_test/framework.h>

#include <lib/core/CHIPError.h>
#include <lib/core/StringBuilderAdapters.h>
#include <lib/support/CHIPMem.h>
#include <lib/support/Span.h>
#include <lib/support/TypeTraits.h>
#include <lib/support/logging/CHIPLogging.h>
#include <lib/support/tests/ExtraPwTestMacros.h>
#include <platform/CHIPDeviceLayer.h>
#include <system/RAIIMockClock.h>
#include <system/SystemLayer.h>
#include <system/SystemPacketBuffer.h>
#include <system/SystemStats.h>

#include <wifipaf/WiFiPAFError.h>
#include <wifipaf/WiFiPAFLayer.h>
#include <wifipaf/WiFiPAFLayerDelegate.h>

namespace chip {
namespace WiFiPAF {

class TestWiFiPAFLayer : public WiFiPAFLayer, private WiFiPAFLayerDelegate, public ::testing::Test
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

    void SetUp() override
    {
        ASSERT_EQ(Init(&DeviceLayer::SystemLayer()), CHIP_NO_ERROR);
        mWiFiPAFTransport = this;
        InitialPafInfo();
    }

    void TearDown() override
    {
        StopTwoPeer();
        Shutdown();
        mWiFiPAFTransport = nullptr;
    }

    CHIP_ERROR WiFiPAFMessageReceived(WiFiPAFSession & RxInfo, System::PacketBufferHandle && msg) override
    {
        if (mTwoPeer)
        {
            (RxInfo.id == kSubId ? mRxBySub : mRxByPub).push_back(msg->DataLength());
        }
        return mRxError;
    }
    CHIP_ERROR WiFiPAFMessageSend(WiFiPAFSession & TxInfo, System::PacketBufferHandle && msg) override
    {
        return mTwoPeer ? TwoPeerSend(TxInfo, std::move(msg)) : CHIP_NO_ERROR;
    }
    CHIP_ERROR WiFiPAFCloseSession(WiFiPAFSession & SessionInfo) override { return mCloseSessionError; }
    bool WiFiPAFResourceAvailable() override { return mResourceAvailable; }
    static constexpr size_t kTestPacketLength     = 100;
    static constexpr size_t kTestPacketLengthLong = 500;

    void SetEndPoint(WiFiPAFEndPoint * pEndPoint) { mEndPoint = pEndPoint; }
    void EpDoClose(uint8_t flags, CHIP_ERROR err) { return mEndPoint->DoClose(flags, err); }
    CHIP_ERROR EpDriveStandAloneAck() { return mEndPoint->DriveStandAloneAck(); }
    CHIP_ERROR EpDoSendStandAloneAck() { return mEndPoint->DoSendStandAloneAck(); }
    void EpSetRxNextSeqNum(SequenceNumber_t seq) { mEndPoint->mPafTP.mRxNextSeqNum = seq; }
    WiFiPAFTP::State_t EpGetTxState() { return mEndPoint->mPafTP.mTxState; }
    bool mResourceAvailable       = true;
    CHIP_ERROR mRxError           = CHIP_NO_ERROR;
    CHIP_ERROR mCloseSessionError = CHIP_NO_ERROR;
    uint8_t EpGetItemsInReorderQueue() { return mEndPoint->ItemsInReorderQueue; }
    void EpSetItemsInReorderQueue(uint8_t count) { mEndPoint->ItemsInReorderQueue = count; }
    bool isSendQueueNull() { return mEndPoint->mSendQueue.IsNull(); }
    uint8_t GetResourceWaitCount() { return mEndPoint->mResourceWaitCount; }
    CHIP_ERROR EpStartReceiveConnectionTimer() { return mEndPoint->StartReceiveConnectionTimer(); }
    bool EpHasReceiveConnectionTimer()
    {
        return mEndPoint->mTimerStateFlags.Has(WiFiPAFEndPoint::TimerStateFlag::kReceiveConnectionTimerRunning);
    }
    WiFiPAFLayer * EpGetWiFiPafLayer() { return mEndPoint->mWiFiPafLayer; }
    void EpParkAckToSend(System::PacketBufferHandle && b) { mEndPoint->mAckToSend = std::move(b); }
    void EpClearAll() { mEndPoint->ClearAll(); }
    bool EpHasSendAckTimer() { return mEndPoint->mTimerStateFlags.Has(WiFiPAFEndPoint::TimerStateFlag::kSendAckTimerRunning); }
    CHIP_ERROR EpStartSendAckTimer() { return mEndPoint->StartSendAckTimer(); }
    bool EpHasParkedAck() { return !mEndPoint->mAckToSend.IsNull(); }
    bool EpStandAloneAckInFlight()
    {
        return mEndPoint->mConnStateFlags.Has(WiFiPAFEndPoint::ConnectionStateFlag::kStandAloneAckInFlight);
    }

    // Two-peer harness: a Commissioner (subscriber) end point and a Commissionable Device (publisher) end point in this
    // layer exchange every frame through a FIFO, under a mock clock, with per-frame loss injection.
    static constexpr uint32_t kSubId    = 1;
    static constexpr uint32_t kPubId    = 2;
    static constexpr uint32_t kStepMs   = 10;
    static constexpr uint8_t kDataFlags = to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) |
        to_underlying(WiFiPAFTP::HeaderFlags::kContinueMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage);
    static constexpr uint8_t kHsFlag     = to_underlying(WiFiPAFTP::HeaderFlags::kHankshake);
    static constexpr uint8_t kAckFlag    = to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck);
    static constexpr uint8_t kMgmtOpFlag = to_underlying(WiFiPAFTP::HeaderFlags::kManagementOpcode);

    struct SentFrame
    {
        bool fromSub;
        uint64_t atMs;
        std::vector<uint8_t> bytes;
        int ack = -1; // -1: no Ack Number field
        int seq = -1; // -1: handshake packet

        uint8_t Flags() const { return bytes[0]; }
        bool IsHandshake() const { return (Flags() & kHsFlag) != 0; }
        bool IsData() const { return !IsHandshake() && (Flags() & kDataFlags) != 0; }
        bool IsStandAloneAck() const { return !IsHandshake() && (Flags() & kDataFlags) == 0; }
    };

    enum class Fate
    {
        kDeliver,
        kDrop,           // lost on the air; the platform confirms the send
        kFailOnPlatform, // not sent; the platform confirms with result false
        kRefuse          // not sent; the platform's send call returns an error and no confirmation follows
    };

    struct PeerEvent
    {
        bool isConfirm;
        bool toSub; // a delivery: the receiver; a confirmation: the sender
        System::PacketBufferHandle buf;
        bool result;
    };

    bool StartTwoPeer(PaftpProtoMode mode)
    {
        SetProtoMode(mode);
        mClock.emplace();
        mTwoPeer           = true;
        WiFiPAFSession pub = {
            .role          = kWiFiPafRole_Publisher,
            .id            = kPubId,
            .peer_id       = kSubId,
            .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x01 },
            .nodeId        = 1,
            .discriminator = 0xF00,
        };
        WiFiPAFSession sub = {
            .role          = kWiFiPafRole_Subscriber,
            .id            = kSubId,
            .peer_id       = kPubId,
            .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x02 },
            .nodeId        = 1,
            .discriminator = 0xF00,
        };
        return NewEndPoint(&mPub, pub, pub.role) == CHIP_NO_ERROR && NewEndPoint(&mSub, sub, sub.role) == CHIP_NO_ERROR;
    }

    void StopTwoPeer()
    {
        if (!mTwoPeer)
        {
            return;
        }
        for (WiFiPAFEndPoint * ep : { mSub, mPub })
        {
            if (IsOpen(ep))
            {
                ep->DoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
            }
        }
        mEvents.clear();
        mSent.clear();
        mRxBySub.clear();
        mRxByPub.clear();
        mFate              = nullptr;
        mTwoPeer           = false;
        mRouteThroughLayer = false;
        mLastError         = CHIP_NO_ERROR;
        mFirstError        = CHIP_NO_ERROR;
        mSub = mPub = nullptr;
        mClock.reset();
        SetProtoMode(PaftpProtoMode::kV4);
        SetFault(PaftpFault::kNone);
    }

    static bool IsOpen(const WiFiPAFEndPoint * ep) { return ep != nullptr && ep->mWiFiPafLayer != nullptr; }
    static uint8_t Version(const WiFiPAFEndPoint * ep) { return ep->mPafTP.GetProtocolVersion(); }
    static uint8_t WindowMax(const WiFiPAFEndPoint * ep) { return ep->mReceiveWindowMaxSize; }
    static void CloseEp(WiFiPAFEndPoint * ep)
    {
        ep->DoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
    }
    static bool IsConnected(const WiFiPAFEndPoint * ep) { return IsOpen(ep) && ep->mState == WiFiPAFEndPoint::kState_Connected; }

    uint64_t NowMs() { return mClock->GetMonotonicMilliseconds64().count(); }

    CHIP_ERROR TwoPeerSend(WiFiPAFSession & TxInfo, System::PacketBufferHandle && msg)
    {
        SentFrame f;
        f.fromSub = (TxInfo.id == kSubId);
        f.atMs    = NowMs();
        f.bytes.assign(msg->Start(), msg->Start() + msg->DataLength());
        if (!f.IsHandshake())
        {
            size_t i = ((f.Flags() & kMgmtOpFlag) != 0) ? 2 : 1;
            if ((f.Flags() & kAckFlag) != 0)
            {
                f.ack = f.bytes[i++];
            }
            f.seq = f.bytes[i];
        }
        const Fate fate = mFate ? mFate(f) : Fate::kDeliver;
        if (fate == Fate::kRefuse)
        {
            return CHIP_ERROR_NOT_CONNECTED;
        }
        mSent.push_back(f);
        if (fate == Fate::kDeliver)
        {
            mEvents.push_back({ false, !f.fromSub, System::PacketBufferHandle::NewWithData(f.bytes.data(), f.bytes.size()), true });
        }
        mEvents.push_back({ true, f.fromSub, nullptr, fate != Fate::kFailOnPlatform });
        return CHIP_NO_ERROR;
    }

    void Pump()
    {
        while (!mEvents.empty())
        {
            PeerEvent ev = std::move(mEvents.front());
            mEvents.pop_front();
            WiFiPAFEndPoint * ep = ev.toSub ? mSub : mPub;
            if (!IsOpen(ep))
            {
                continue;
            }
            if (ev.isConfirm)
            {
                mLastError = ep->HandleSendConfirmationReceived(ev.result);
            }
            else if (mRouteThroughLayer)
            {
                mLastError = OnWiFiPAFMessageReceived(ep->mSessionInfo, std::move(ev.buf)) ? CHIP_NO_ERROR : CHIP_ERROR_INTERNAL;
            }
            else
            {
                mLastError = ep->Receive(std::move(ev.buf));
            }
            if (mFirstError == CHIP_NO_ERROR)
            {
                mFirstError = mLastError;
            }
        }
    }

    void AdvanceMs(uint64_t ms)
    {
        auto & loop = static_cast<System::LayerSelectLoop &>(DeviceLayer::SystemLayer());
        for (uint64_t t = 0; t < ms; t += kStepMs)
        {
            mClock->AdvanceMonotonic(System::Clock::Milliseconds64(kStepMs));
            loop.PrepareEvents();
            loop.HandleEvents();
            Pump();
        }
    }

    void Connect()
    {
        ASSERT_SUCCESS(mSub->StartConnect());
        Pump();
    }

    CHIP_ERROR SendMsg(WiFiPAFEndPoint * ep, size_t len)
    {
        auto buf = System::PacketBufferHandle::New(len);
        VerifyOrReturnError(!buf.IsNull(), CHIP_ERROR_NO_MEMORY);
        buf->SetDataLength(len);
        memset(buf->Start(), 0x5a, len);
        CHIP_ERROR err = ep->Send(std::move(buf));
        Pump();
        return err;
    }

    std::vector<const SentFrame *> Frames(bool fromSub, bool (SentFrame::*kind)() const) const
    {
        std::vector<const SentFrame *> out;
        for (const auto & f : mSent)
        {
            if (f.fromSub == fromSub && (f.*kind)())
            {
                out.push_back(&f);
            }
        }
        return out;
    }

    bool mTwoPeer           = false;
    bool mRouteThroughLayer = false;
    WiFiPAFEndPoint * mSub  = nullptr;
    WiFiPAFEndPoint * mPub  = nullptr;
    CHIP_ERROR mLastError   = CHIP_NO_ERROR;
    CHIP_ERROR mFirstError  = CHIP_NO_ERROR; // the first error an end point returned to Pump()
    std::function<Fate(const SentFrame &)> mFate;
    std::deque<PeerEvent> mEvents;
    std::vector<SentFrame> mSent;
    std::vector<size_t> mRxBySub;
    std::vector<size_t> mRxByPub;
    std::optional<System::Clock::Internal::RAIIMockClock> mClock;

private:
    WiFiPAFEndPoint * mEndPoint;
};

// Regression: a closed WiFiPAFEndPoint must not be revivable. ClearAll() (called at the end of
// FinalizeClose) nulls mWiFiPafLayer; if it also left mState at a non-closed value, the DoClose()
// guard would re-open and a second close trigger -- e.g. a retransmit/ack timer that still
// references this endpoint and fires after it closed -- would re-enter and dereference the null
// mWiFiPafLayer. Two DoClose() calls reproduce it through the production path.
TEST_F(TestWiFiPAFLayer, FinalizeCloseIsIdempotentAcrossDoubleClose)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Subscriber,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };
    WiFiPAFEndPoint * ep = nullptr;
    ASSERT_EQ(NewEndPoint(&ep, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(ep, nullptr);
    SetEndPoint(ep);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    ep->mState = WiFiPAFEndPoint::kState_Connected;

    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, CHIP_ERROR_INTERNAL);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, CHIP_ERROR_INTERNAL);
    SUCCEED();
}

// A closed publisher session whose publish was cancelled is reported once, with its publish id, so that a
// device that is still commissionable can publish again.
TEST_F(TestWiFiPAFLayer, ClosedPublisherSessionIsReportedOnce)
{
    struct Reports
    {
        int count          = 0;
        uint32_t publishId = 0;
    } reports;
    SetPublisherSessionClosedHandler(
        [](void * appState, uint32_t publishId) {
            auto * r = static_cast<Reports *>(appState);
            r->count++;
            r->publishId = publishId;
        },
        &reports);

    auto openAndCloseTwice = [this](WiFiPafRole role, uint32_t id) {
        WiFiPAFSession sessionInfo = {
            .role          = role,
            .id            = id,
            .peer_id       = 1,
            .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
            .nodeId        = 1,
            .discriminator = 0xF00,
        };
        WiFiPAFEndPoint * ep = nullptr;
        ASSERT_EQ(NewEndPoint(&ep, sessionInfo, role), CHIP_NO_ERROR);
        ASSERT_NE(ep, nullptr);
        SetEndPoint(ep);
        ep->mState = WiFiPAFEndPoint::kState_Connected;
        EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
        EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
    };

    openAndCloseTwice(kWiFiPafRole_Subscriber, 3);
    EXPECT_EQ(reports.count, 0);

    openAndCloseTwice(kWiFiPafRole_Publisher, 7);
    EXPECT_EQ(reports.count, 1);
    EXPECT_EQ(reports.publishId, 7u);

    // A publisher session whose publish could not be cancelled is not reported.
    mCloseSessionError = CHIP_ERROR_INTERNAL;
    openAndCloseTwice(kWiFiPafRole_Publisher, 8);
    EXPECT_EQ(reports.count, 1);
    EXPECT_EQ(reports.publishId, 7u);
    mCloseSessionError = CHIP_NO_ERROR;

    SetPublisherSessionClosedHandler(nullptr, nullptr);
}

TEST_F(TestWiFiPAFLayer, CheckWiFiPAFTransportCapabilitiesRequestMessage)
{
    auto buf = System::PacketBufferHandle::New(100);
    ASSERT_FALSE(buf.IsNull());

    PAFTransportCapabilitiesRequestMessage msg{};
    msg.SetSupportedProtocolVersion(0, CHIP_PAF_TRANSPORT_PROTOCOL_MIN_SUPPORTED_VERSION);
    msg.mMtu        = CHIP_PAF_DEFAULT_MTU;
    msg.mWindowSize = PAF_MAX_RECEIVE_WINDOW_SIZE;

    ASSERT_EQ(msg.Encode(buf), CHIP_NO_ERROR);
    ChipLogByteSpan(Test, ByteSpan(buf->Start(), buf->DataLength()));

    PAFTransportCapabilitiesRequestMessage msgVerify;
    ASSERT_EQ(PAFTransportCapabilitiesRequestMessage::Decode(buf, msgVerify), CHIP_NO_ERROR);
    EXPECT_EQ(memcmp(msg.mSupportedProtocolVersions, msgVerify.mSupportedProtocolVersions, sizeof(msg.mSupportedProtocolVersions)),
              0);
    EXPECT_EQ(msg.mMtu, msgVerify.mMtu);
    EXPECT_EQ(msg.mWindowSize, msgVerify.mWindowSize);
}

TEST_F(TestWiFiPAFLayer, CheckWiFiPAFTransportCapabilitiesResponseMessage)
{
    auto buf = System::PacketBufferHandle::New(100);
    ASSERT_FALSE(buf.IsNull());

    PAFTransportCapabilitiesResponseMessage msg{};
    msg.mSelectedProtocolVersion = CHIP_PAF_TRANSPORT_PROTOCOL_MAX_SUPPORTED_VERSION;
    msg.mFragmentSize            = CHIP_PAF_DEFAULT_MTU;
    msg.mWindowSize              = PAF_MAX_RECEIVE_WINDOW_SIZE;

    EXPECT_EQ(msg.Encode(buf), CHIP_NO_ERROR);
    ChipLogByteSpan(Test, ByteSpan(buf->Start(), buf->DataLength()));

    PAFTransportCapabilitiesResponseMessage msgVerify;
    ASSERT_EQ(PAFTransportCapabilitiesResponseMessage::Decode(buf, msgVerify), CHIP_NO_ERROR);
    EXPECT_EQ(msg.mSelectedProtocolVersion, msgVerify.mSelectedProtocolVersion);
    EXPECT_EQ(msg.mFragmentSize, msgVerify.mFragmentSize);
    EXPECT_EQ(msg.mWindowSize, msgVerify.mWindowSize);
}

TEST_F(TestWiFiPAFLayer, CheckPafSession)
{
    // Add the 1st session by giving node_id, discriminator
    WiFiPAF::WiFiPAFSession sessionInfo = { .role = kWiFiPafRole_Subscriber, .nodeId = 0x1, .discriminator = 0xF01 };
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccNodeInfo, sessionInfo), CHIP_NO_ERROR);

    // Add the 2nd session
    sessionInfo = { .role = WiFiPAF::WiFiPafRole::kWiFiPafRole_Subscriber, .nodeId = 0x2, .discriminator = 0xF02 };
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccNodeInfo, sessionInfo), CHIP_NO_ERROR);

    // Add the 3rd session => expect: no space
    sessionInfo.id = 0x3;
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_ERROR_PROVIDER_LIST_EXHAUSTED);

    // Get the session info by giving node_id
    sessionInfo.nodeId          = 0x1;
    auto pPafSessionInfo_nodeid = GetPAFInfo(PafInfoAccess::kAccNodeId, sessionInfo);
    pPafSessionInfo_nodeid->id  = 0x1;
    EXPECT_EQ(pPafSessionInfo_nodeid->nodeId, 0x1u);
    EXPECT_EQ(pPafSessionInfo_nodeid->discriminator, 0xF01);

    // Get the session info by giving the discriminator
    sessionInfo.discriminator = 0xF01;
    auto pPafSessionInfo_disc = GetPAFInfo(PafInfoAccess::kAccDisc, sessionInfo);
    EXPECT_NE(pPafSessionInfo_disc, nullptr);
    EXPECT_EQ(pPafSessionInfo_disc->nodeId, 0x1u);
    pPafSessionInfo_disc->id = 1;

    sessionInfo.discriminator = 0xF02;
    pPafSessionInfo_disc      = GetPAFInfo(PafInfoAccess::kAccDisc, sessionInfo);
    EXPECT_NE(pPafSessionInfo_disc, nullptr);
    EXPECT_EQ(pPafSessionInfo_disc->nodeId, 0x2u);
    EXPECT_EQ(pPafSessionInfo_disc->discriminator, 0xF02);
    pPafSessionInfo_disc->id = 2;

    // Get the session info by giving the session id
    sessionInfo.id          = 0x1;
    auto pPafSessionInfo_id = GetPAFInfo(PafInfoAccess::kAccSessionId, sessionInfo);
    EXPECT_NE(pPafSessionInfo_id, nullptr);
    EXPECT_EQ(pPafSessionInfo_id->nodeId, 0x1u);
    EXPECT_EQ(pPafSessionInfo_id->discriminator, 0xF01);

    // Remove the session
    sessionInfo.id = 0x1;
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    sessionInfo.id = 0x2;
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);

    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccNodeInfo, sessionInfo), CHIP_ERROR_NOT_IMPLEMENTED);
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_ERROR_NOT_FOUND);
}

TEST_F(TestWiFiPAFLayer, CheckPafSessionKeyedOnDiscriminator)
{
    // A discriminator of 0 is in range, and it is also the value of kUndefinedNodeId,
    // so a caller that has only a discriminator must not borrow the nodeId key to
    // register the session.
    WiFiPAF::WiFiPAFSession sessionInfo = { .role = kWiFiPafRole_Subscriber, .discriminator = 0 };
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccDisc, sessionInfo), CHIP_NO_ERROR);

    // Adding the same discriminator again finds the existing slot rather than taking
    // a second one.
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccDisc, sessionInfo), CHIP_NO_ERROR);

    WiFiPAFSession * pSession = GetPAFInfo(PafInfoAccess::kAccDisc, sessionInfo);
    ASSERT_NE(pSession, nullptr);
    EXPECT_EQ(pSession->discriminator, 0);
    EXPECT_EQ(pSession->role, kWiFiPafRole_Subscriber);
    EXPECT_EQ(pSession->nodeId, kUndefinedNodeId);
    EXPECT_EQ(pSession->id, kUndefinedWiFiPafSessionId);

    // A second discriminator takes the other slot, and a third has nowhere to go.
    WiFiPAF::WiFiPAFSession secondInfo = { .role = kWiFiPafRole_Subscriber, .discriminator = 0xF01 };
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccDisc, secondInfo), CHIP_NO_ERROR);
    WiFiPAF::WiFiPAFSession thirdInfo = { .role = kWiFiPafRole_Subscriber, .discriminator = 0xF02 };
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccDisc, thirdInfo), CHIP_ERROR_PROVIDER_LIST_EXHAUSTED);

    // Removing by discriminator frees the slot it was added under.
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccDisc, sessionInfo), CHIP_NO_ERROR);
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccDisc, sessionInfo), CHIP_ERROR_NOT_FOUND);
    EXPECT_EQ(GetPAFInfo(PafInfoAccess::kAccDisc, sessionInfo), nullptr);

    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccDisc, thirdInfo), CHIP_NO_ERROR);
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccDisc, secondInfo), CHIP_NO_ERROR);
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccDisc, thirdInfo), CHIP_NO_ERROR);
}

// Run under ASan to catch regressions of the heap-buffer-overflow read.
TEST_F(TestWiFiPAFLayer, GetPktSnRejectsShortFragment)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;

    // Flag byte 0x2B sets kFragmentAck and kManagementOpcode, pushing SnOffset
    // to 3 (header + mgmt-op + ack). With a 3-byte buffer, dereferencing
    // pHead + 3 is a heap-buffer-overflow read.
    constexpr uint8_t kShortFragmentWithMaxFlags[] = { 0x2B, 0x8F, 0x2B };
    auto packet = System::PacketBufferHandle::NewWithData(kShortFragmentWithMaxFlags, sizeof(kShortFragmentWithMaxFlags));
    ASSERT_FALSE(packet.IsNull());

    EXPECT_EQ(newEndPoint->Receive(std::move(packet)), CHIP_ERROR_MESSAGE_INCOMPLETE);

    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
}

TEST_F(TestWiFiPAFLayer, CheckRunAsCommissioner)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Subscriber,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    EXPECT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    EXPECT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;
    SetWiFiPAFState(State::kInitialized);
    EXPECT_EQ(GetWiFiPAFState(), State::kInitialized);

    EXPECT_EQ(newEndPoint->StartConnect(), CHIP_NO_ERROR);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Connected;

    // Send the capability request packet
    constexpr uint8_t bufCapReq[] = { 0x65, 0x6c, 0x04, 0x00, 0x00, 0x00, 0x5e, 0x01, 0x06 };
    auto packetCapReq             = System::PacketBufferHandle::NewWithData(bufCapReq, sizeof(bufCapReq));
    EXPECT_EQ(SendMessage(sessionInfo, std::move(packetCapReq)), CHIP_NO_ERROR);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Receive the capability response packet
    constexpr uint8_t bufCapResp[] = { 0x65, 0x6c, 0x04, 0x5b, 0x01, 0x06 };
    auto packetCapResp             = System::PacketBufferHandle::NewWithData(bufCapResp, sizeof(bufCapResp));
    newEndPoint->mState            = WiFiPAFEndPoint::kState_Connecting;
    EXPECT_EQ(OnWiFiPAFMessageReceived(sessionInfo, std::move(packetCapResp)), true);

    // Send a packet
    auto buf = System::PacketBufferHandle::New(kTestPacketLength);
    buf->SetDataLength(kTestPacketLength);
    memset(buf->Start(), 0, buf->DataLength());
    EXPECT_EQ(SendMessage(sessionInfo, std::move(buf)), CHIP_NO_ERROR);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    constexpr uint8_t buf_rx[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x01,
        0x01,
        0x00,
        0x00, // payload
    };

    // Receive a pcaket
    auto packet_rx = System::PacketBufferHandle::NewWithData(buf_rx, sizeof(buf_rx));
    EXPECT_EQ(packet_rx->DataLength(), static_cast<size_t>(5));
    EXPECT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);

    EXPECT_EQ(EpDriveStandAloneAck(), CHIP_NO_ERROR);
    EXPECT_EQ(EpDoSendStandAloneAck(), CHIP_NO_ERROR);

    // Close the session
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
}

TEST_F(TestWiFiPAFLayer, CheckRunAsCommissionee)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    EXPECT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    EXPECT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;

    // Receive the Capability_Request packet
    constexpr uint8_t bufCapReq[] = { 0x65, 0x6c, 0x04, 0x00, 0x00, 0x00, 0x5e, 0x01, 0x06 };
    auto packetCapReq             = System::PacketBufferHandle::NewWithData(bufCapReq, sizeof(bufCapReq));
    EXPECT_EQ(OnWiFiPAFMessageReceived(sessionInfo, std::move(packetCapReq)), true);

    // Reply the Capability Response packet
    constexpr uint8_t bufCapResp[] = { 0x65, 0x6c, 0x04, 0x5b, 0x01, 0x06 };
    auto packetCapResp             = System::PacketBufferHandle::NewWithData(bufCapResp, sizeof(bufCapResp));
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    EXPECT_EQ(SendMessage(sessionInfo, std::move(packetCapResp)), CHIP_NO_ERROR);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Send a long packet
    auto buf = System::PacketBufferHandle::New(kTestPacketLengthLong);
    buf->SetDataLength(kTestPacketLengthLong);
    memset(buf->Start(), 0, buf->DataLength());
    EXPECT_EQ(SendMessage(sessionInfo, std::move(buf)), CHIP_NO_ERROR);
    EXPECT_EQ(EpGetTxState(), WiFiPAFTP::kState_InProgress);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    EXPECT_EQ(EpGetTxState(), WiFiPAFTP::kState_Complete);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Send a normal packet
    buf = System::PacketBufferHandle::New(kTestPacketLength);
    buf->SetDataLength(kTestPacketLength);
    memset(buf->Start(), 0, buf->DataLength());
    EXPECT_EQ(SendMessage(sessionInfo, std::move(buf)), CHIP_NO_ERROR);
    EXPECT_EQ(EpGetTxState(), WiFiPAFTP::kState_Complete);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Receive a packet, sn#1
    constexpr uint8_t buf_rx[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x01,
        0x01, // sn
        0x00,
        0x00, // payload
    };
    auto packet_rx = System::PacketBufferHandle::NewWithData(buf_rx, sizeof(buf_rx));
    EXPECT_EQ(packet_rx->DataLength(), static_cast<size_t>(5));
    EpSetRxNextSeqNum(1);
    EXPECT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);

    // Receive the duplicate packet
    packet_rx = System::PacketBufferHandle::NewWithData(buf_rx, sizeof(buf_rx));
    EXPECT_EQ(packet_rx->DataLength(), static_cast<size_t>(5));
    EXPECT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);

    // Test Reordering
    // Receive pkt sn#3
    constexpr uint8_t buf_rx_sn3[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x1,
        0x03, // sn
        0x00,
        0x00, // payload
    };
    packet_rx = System::PacketBufferHandle::NewWithData(buf_rx_sn3, sizeof(buf_rx_sn3));
    EXPECT_EQ(packet_rx->DataLength(), static_cast<size_t>(5));
    EXPECT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);

    // Receive pkt sn#2
    constexpr uint8_t buf_rx_sn2[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x01,
        0x02, // sn
        0x00,
        0x00, // payload
    };
    packet_rx = System::PacketBufferHandle::NewWithData(buf_rx_sn2, sizeof(buf_rx_sn2));
    EXPECT_EQ(packet_rx->DataLength(), static_cast<size_t>(5));
    EXPECT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);

    // Test, send chained packet
    constexpr uint8_t buf_chain[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage),
        0x01,
        0x01,
        0x00,
        0x00, // payload
    };
    auto packet_c1 = System::PacketBufferHandle::NewWithData(buf_chain, sizeof(buf_chain));
    auto packet_c2 = System::PacketBufferHandle::NewWithData(buf_chain, sizeof(buf_chain));
    packet_c1->AddToEnd(std::move(packet_c2));
    EXPECT_EQ(packet_c1->HasChainedBuffer(), true);
    EXPECT_EQ(newEndPoint->Send(std::move(packet_c1)), CHIP_NO_ERROR);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Test, Send the packet while resource is unavaialbe -> available
    mResourceAvailable   = false;
    auto packet_resource = System::PacketBufferHandle::NewWithData(buf_chain, sizeof(buf_chain));
    EXPECT_EQ(newEndPoint->Send(std::move(packet_resource)), CHIP_NO_ERROR);
    // break because resource is unavailable
    EXPECT_EQ(isSendQueueNull(), false);
    EXPECT_GT(GetResourceWaitCount(), 0);
    // Resource is available now
    mResourceAvailable = true;
    // PAF packets should be sent within a second

    System::Clock::Internal::RAIIMockClock clock;

    constexpr System::Clock::Seconds64 pauseSec = System::Clock::Seconds64(2);
    clock.SetMonotonic(pauseSec);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    // PAF packet has been sent
    EXPECT_EQ(isSendQueueNull(), true);
    EXPECT_EQ(GetResourceWaitCount(), 0);

    // Close the session
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
}

// A message completed from the reorder queue that the transport rejects closes the endpoint,
// which empties the queue. The drain must stop there: decrementing the count afterwards wrapped
// it to 255, and the endpoint went back to the pool with that count.
TEST_F(TestWiFiPAFLayer, RejectedMessageFromReorderQueueLeavesQueueEmpty)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;

    // Complete the PAFTP handshake.
    constexpr uint8_t bufCapReq[] = { 0x65, 0x6c, 0x04, 0x00, 0x00, 0x00, 0x5e, 0x01, 0x06 };
    auto packetCapReq             = System::PacketBufferHandle::NewWithData(bufCapReq, sizeof(bufCapReq));
    EXPECT_EQ(OnWiFiPAFMessageReceived(sessionInfo, std::move(packetCapReq)), true);
    constexpr uint8_t bufCapResp[] = { 0x65, 0x6c, 0x04, 0x5b, 0x01, 0x06 };
    auto packetCapResp             = System::PacketBufferHandle::NewWithData(bufCapResp, sizeof(bufCapResp));
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    EXPECT_EQ(SendMessage(sessionInfo, std::move(packetCapResp)), CHIP_NO_ERROR);
    EXPECT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Two one-fragment messages: header flags, sequence number, message length, payload.
    constexpr uint8_t kStartEnd =
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage);
    constexpr uint8_t bufSn2[] = { kStartEnd, 0x02, 0x01, 0x00, 0xaa };
    constexpr uint8_t bufSn3[] = { kStartEnd, 0x03, 0x01, 0x00, 0xbb };
    EpSetRxNextSeqNum(2);

    // sn#3 arrives first and waits in the reorder queue for sn#2.
    EXPECT_EQ(newEndPoint->Receive(System::PacketBufferHandle::NewWithData(bufSn3, sizeof(bufSn3))), CHIP_NO_ERROR);
    EXPECT_EQ(EpGetItemsInReorderQueue(), 1);

    // sn#2 completes a message the transport rejects, which closes the endpoint.
    mRxError = CHIP_ERROR_INVALID_MESSAGE_LENGTH;
    EXPECT_EQ(newEndPoint->Receive(System::PacketBufferHandle::NewWithData(bufSn2, sizeof(bufSn2))),
              CHIP_ERROR_INVALID_MESSAGE_LENGTH);
    EXPECT_EQ(EpGetWiFiPafLayer(), nullptr);
    EXPECT_EQ(EpGetItemsInReorderQueue(), 0);

    // The next session on this endpoint starts with an empty reorder queue.
    WiFiPAFEndPoint * reused = nullptr;
    ASSERT_EQ(NewEndPoint(&reused, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_EQ(reused, newEndPoint);
    EXPECT_EQ(EpGetItemsInReorderQueue(), 0);
}

// Endpoints are reused from a pool through Init(), so a reorder-queue count left behind by an
// earlier session must not carry over to the next one.
TEST_F(TestWiFiPAFLayer, InitResetsReorderQueueCount)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * ep = nullptr;
    ASSERT_EQ(NewEndPoint(&ep, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(ep, nullptr);
    SetEndPoint(ep);
    ep->mState = WiFiPAFEndPoint::kState_Connected;
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
    ASSERT_EQ(EpGetWiFiPafLayer(), nullptr);

    // The value the wrap used to leave on a freed endpoint.
    EpSetItemsInReorderQueue(255);

    WiFiPAFEndPoint * reused = nullptr;
    ASSERT_EQ(NewEndPoint(&reused, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_EQ(reused, ep);
    EXPECT_EQ(EpGetItemsInReorderQueue(), 0);
}

// TODO: Currently, chip::System::Layer lacks a unified virtual test abstraction
// (such as `ServiceScheduledTimers()` or `StepEventLoop()`) allowing standalone unit
// test runners to synchronously dispatch expired timer callbacks across diverse platform
// implementations (POSIX Sockets, LwIP, FreeRTOS).
// Consequently, this test directly downcasts to `System::LayerSelectLoop` internals to manually
// extract and run pending timer entries, restricting execution exclusively to Sockets builds.
#if CHIP_SYSTEM_CONFIG_USE_SOCKETS
TEST_F(TestWiFiPAFLayer, ReceiveConnectionTimerTimeout)
{
    System::Clock::Internal::RAIIMockClock clock;

    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    EXPECT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);

    EXPECT_EQ(EpStartReceiveConnectionTimer(), CHIP_NO_ERROR);
    EXPECT_TRUE(EpHasReceiveConnectionTimer());

    // Advance mock clock past connection timeout deadline.
    clock.AdvanceMonotonic(System::Clock::Milliseconds64(PAFTP_CONN_RSP_TIMEOUT_MS + 100));

    // Directly drive the underlying POSIX select loop to dispatch the expired timer.
    static_cast<System::LayerSelectLoop &>(DeviceLayer::SystemLayer()).PrepareEvents();
    static_cast<System::LayerSelectLoop &>(DeviceLayer::SystemLayer()).HandleEvents();

    // Verify timer expired, flag cleared, and endpoint closed successfully.
    EXPECT_FALSE(EpHasReceiveConnectionTimer());

    EXPECT_EQ(EpGetWiFiPafLayer(), nullptr);
}
#endif // CHIP_SYSTEM_CONFIG_USE_SOCKETS

TEST_F(TestWiFiPAFLayer, ShutdownClosesStalledEndpoints)
{
    int closedReports = 0;
    SetPublisherSessionClosedHandler([](void * appState, uint32_t) { (*static_cast<int *>(appState))++; }, &closedReports);

    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    EXPECT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);

    Shutdown();

    // Verify the endpoint is closed and dissociated from the layer
    EXPECT_EQ(EpGetWiFiPafLayer(), nullptr);
    EXPECT_EQ(closedReports, 0);

    SetPublisherSessionClosedHandler(nullptr, nullptr);
}

// kSystemLayer_NumPacketBufs counts every PacketBuffer only for the CHIP heap and pool backends.
// On LwIP the value is set from lwIP's pbuf pool statistics, or does not exist with custom pools.
#if CHIP_SYSTEM_CONFIG_PROVIDE_STATISTICS && (CHIP_SYSTEM_PACKETBUFFER_FROM_CHIP_HEAP || CHIP_SYSTEM_PACKETBUFFER_FROM_CHIP_POOL)
// ClearAll() must release any PacketBufferHandle the endpoint still owns. Park one in a handle
// member, then check ClearAll() returns it to the pool.
TEST_F(TestWiFiPAFLayer, ClearAllReleasesOwnedBuffer)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Subscriber,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);

    auto * inUse                 = chip::System::Stats::GetResourcesInUse();
    const int baselinePacketBufs = inUse[chip::System::Stats::kSystemLayer_NumPacketBufs];

    // Park a live packet buffer in a handle member.
    auto buf = System::PacketBufferHandle::New(kTestPacketLength);
    ASSERT_FALSE(buf.IsNull());
    EXPECT_GT(static_cast<int>(inUse[chip::System::Stats::kSystemLayer_NumPacketBufs]), baselinePacketBufs);
    EpParkAckToSend(std::move(buf));

    EpClearAll();

    // The buffer must be back in the pool.
    EXPECT_EQ(static_cast<int>(inUse[chip::System::Stats::kSystemLayer_NumPacketBufs]), baselinePacketBufs);
}

// A Subscriber closed with a non-fatal error reaches ClearAll() via FinalizeClose without going
// through Free() (the endpoint is kept to signal close). A pending ack owned at that point must
// still be released.
TEST_F(TestWiFiPAFLayer, SubscriberNonFatalCloseReleasesPendingAck)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Subscriber,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Connected;

    auto * inUse                 = chip::System::Stats::GetResourcesInUse();
    const int baselinePacketBufs = inUse[chip::System::Stats::kSystemLayer_NumPacketBufs];

    // A pending stand-alone ack, as if queued when the close arrives.
    auto buf = System::PacketBufferHandle::New(kTestPacketLength);
    ASSERT_FALSE(buf.IsNull());
    EXPECT_GT(static_cast<int>(inUse[chip::System::Stats::kSystemLayer_NumPacketBufs]), baselinePacketBufs);
    EpParkAckToSend(std::move(buf));

    // Subscriber + non-fatal error: FinalizeClose skips Free(), then calls ClearAll().
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, CHIP_ERROR_INTERNAL);

    // The pending ack must be back in the pool.
    EXPECT_EQ(static_cast<int>(inUse[chip::System::Stats::kSystemLayer_NumPacketBufs]), baselinePacketBufs);

    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
}
#endif // CHIP_SYSTEM_CONFIG_PROVIDE_STATISTICS && CHIP heap or pool PacketBuffers

// FlushPendingAcks() exists so a pending ack can be forced out before the radio is
// occupied by Wi-Fi association. Letting the send-ack timer deliver it instead would
// transmit mid-association, where the frame is dropped and the peer is left with a
// sequence gap PAFTP cannot repair.
TEST_F(TestWiFiPAFLayer, FlushPendingAcksSendsPendingAckImmediately)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;

    // Complete the PAFTP handshake first, otherwise the next packet received is
    // taken to be the capabilities request rather than data.
    constexpr uint8_t bufCapReq[] = { 0x65, 0x6c, 0x04, 0x00, 0x00, 0x00, 0x5e, 0x01, 0x06 };
    auto packetCapReq             = System::PacketBufferHandle::NewWithData(bufCapReq, sizeof(bufCapReq));
    ASSERT_EQ(OnWiFiPAFMessageReceived(sessionInfo, std::move(packetCapReq)), true);
    constexpr uint8_t bufCapResp[] = { 0x65, 0x6c, 0x04, 0x5b, 0x01, 0x06 };
    auto packetCapResp             = System::PacketBufferHandle::NewWithData(bufCapResp, sizeof(bufCapResp));
    ASSERT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    ASSERT_EQ(SendMessage(sessionInfo, std::move(packetCapResp)), CHIP_NO_ERROR);
    ASSERT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    // Receiving a data fragment leaves an ack owed, deferred to the send-ack timer.
    constexpr uint8_t buf_rx[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x01,
        0x01, // sn
        0x00,
        0x00, // payload
    };
    auto packet_rx = System::PacketBufferHandle::NewWithData(buf_rx, sizeof(buf_rx));
    EpSetRxNextSeqNum(1);
    ASSERT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);
    ASSERT_TRUE(EpHasSendAckTimer());
    ASSERT_FALSE(EpStandAloneAckInFlight());

    FlushPendingAcks();

    // The ack has been handed to the transport and the timer disarmed, so nothing
    // is left to fire once association starts.
    EXPECT_TRUE(EpStandAloneAckInFlight());
    EXPECT_FALSE(EpHasSendAckTimer());

    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
}

// FlushPendingAcks() runs on every association, including the overwhelming majority
// with no PAF session and nothing owed. It must not send anything then: a stand-alone
// ack consumes a receive-window slot and must itself be acknowledged.
TEST_F(TestWiFiPAFLayer, FlushPendingAcksIsNoOpWhenNothingOwed)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    // No endpoints at all.
    FlushPendingAcks();

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);

    // Connected, but nothing received, so no ack is owed.
    newEndPoint->mState = WiFiPAFEndPoint::kState_Connected;
    FlushPendingAcks();
    EXPECT_FALSE(EpStandAloneAckInFlight());

    // An endpoint still handshaking must be skipped even with the send-ack timer armed: the peer
    // has no established window to ack into.
    newEndPoint->mState = WiFiPAFEndPoint::kState_Connecting;
    ASSERT_EQ(EpStartSendAckTimer(), CHIP_NO_ERROR);
    ASSERT_TRUE(EpHasSendAckTimer());
    FlushPendingAcks();
    EXPECT_FALSE(EpStandAloneAckInFlight());
    EXPECT_TRUE(EpHasSendAckTimer());

    newEndPoint->mState = WiFiPAFEndPoint::kState_Connected;
    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
}

// DrivePendingSends() covers the case FlushPendingAcks() cannot. Once the platform
// reports no transport resource, DriveStandAloneAck() has already stopped the send-ack timer and
// parked the ack, so the flush finds nothing to move.  Only DriveSending() gets that ack out, and
// without it the peer waits on a sequence number that never arrives.
TEST_F(TestWiFiPAFLayer, DrivePendingSendsReleasesAckParkedWhileResourceUnavailable)
{
    WiFiPAFSession sessionInfo = {
        .role          = kWiFiPafRole_Publisher,
        .id            = 1,
        .peer_id       = 1,
        .peer_addr     = { 0xd0, 0x17, 0x69, 0xee, 0x7f, 0x3c },
        .nodeId        = 1,
        .discriminator = 0xF00,
    };

    WiFiPAFEndPoint * newEndPoint = nullptr;
    ASSERT_EQ(NewEndPoint(&newEndPoint, sessionInfo, sessionInfo.role), CHIP_NO_ERROR);
    ASSERT_NE(newEndPoint, nullptr);
    SetEndPoint(newEndPoint);
    EXPECT_EQ(AddPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    newEndPoint->mState = WiFiPAFEndPoint::kState_Ready;

    constexpr uint8_t bufCapReq[] = { 0x65, 0x6c, 0x04, 0x00, 0x00, 0x00, 0x5e, 0x01, 0x06 };
    auto packetCapReq             = System::PacketBufferHandle::NewWithData(bufCapReq, sizeof(bufCapReq));
    ASSERT_EQ(OnWiFiPAFMessageReceived(sessionInfo, std::move(packetCapReq)), true);
    constexpr uint8_t bufCapResp[] = { 0x65, 0x6c, 0x04, 0x5b, 0x01, 0x06 };
    auto packetCapResp             = System::PacketBufferHandle::NewWithData(bufCapResp, sizeof(bufCapResp));
    ASSERT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);
    ASSERT_EQ(SendMessage(sessionInfo, std::move(packetCapResp)), CHIP_NO_ERROR);
    ASSERT_EQ(HandleWriteConfirmed(sessionInfo, true), CHIP_NO_ERROR);

    constexpr uint8_t buf_rx[] = {
        to_underlying(WiFiPAFTP::HeaderFlags::kStartMessage) | to_underlying(WiFiPAFTP::HeaderFlags::kEndMessage) |
            to_underlying(WiFiPAFTP::HeaderFlags::kFragmentAck),
        0x01,
        0x01, // sn
        0x00,
        0x00, // payload
    };
    auto packet_rx = System::PacketBufferHandle::NewWithData(buf_rx, sizeof(buf_rx));
    EpSetRxNextSeqNum(1);
    ASSERT_EQ(newEndPoint->Receive(std::move(packet_rx)), CHIP_NO_ERROR);
    ASSERT_TRUE(EpHasSendAckTimer());

    // The radio is busy, as it is for the whole of a Wi-Fi association.
    mResourceAvailable = false;
    FlushPendingAcks();

    // The timer is gone and the ack is parked, so a second flush cannot help.
    EXPECT_FALSE(EpHasSendAckTimer());
    EXPECT_TRUE(EpHasParkedAck());
    EXPECT_FALSE(EpStandAloneAckInFlight());
    EXPECT_GT(GetResourceWaitCount(), 0);
    FlushPendingAcks();
    EXPECT_FALSE(EpStandAloneAckInFlight());

    // Driving the sends once the radio is free again does get it out.
    mResourceAvailable = true;
    DrivePendingSends();
    EXPECT_TRUE(EpStandAloneAckInFlight());

    EXPECT_EQ(RmPafSession(PafInfoAccess::kAccSessionId, sessionInfo), CHIP_NO_ERROR);
    EpDoClose(kWiFiPAFCloseFlag_AbortTransmission, WIFIPAF_ERROR_APP_CLOSED_CONNECTION);
}

// PAFTP protocol versions offered and accepted in each prototype mode (CHIP_PAFTP_PROTO_MODE): a version 5 Commissioner
// falls back to version 4 with a version 4 device, and the reverse.
TEST_F(TestWiFiPAFLayer, ProtoModeSelectsOfferedVersion)
{
    PAFTransportCapabilitiesRequestMessage v4Req{};
    v4Req.SetSupportedProtocolVersion(0, kWiFiPAFTransportProtocolVersion_V1);
    PAFTransportCapabilitiesRequestMessage v5Req{};
    v5Req.SetSupportedProtocolVersion(0, kWiFiPAFTransportProtocolVersion_V5);
    v5Req.SetSupportedProtocolVersion(1, kWiFiPAFTransportProtocolVersion_V1);
    PAFTransportCapabilitiesRequestMessage v6Req{};
    v6Req.SetSupportedProtocolVersion(0, kWiFiPAFTransportProtocolVersion_V6FreeAck);
    v6Req.SetSupportedProtocolVersion(1, kWiFiPAFTransportProtocolVersion_V1);

    SetProtoMode(PaftpProtoMode::kV4);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v4Req), kWiFiPAFTransportProtocolVersion_V1);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v5Req), kWiFiPAFTransportProtocolVersion_V1);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v6Req), kWiFiPAFTransportProtocolVersion_V1);

    for (PaftpProtoMode mode : { PaftpProtoMode::kV5Timer, PaftpProtoMode::kV5Triggered })
    {
        SetProtoMode(mode);
        EXPECT_EQ(GetHighestSupportedProtocolVersion(v4Req), kWiFiPAFTransportProtocolVersion_V1);
        EXPECT_EQ(GetHighestSupportedProtocolVersion(v5Req), kWiFiPAFTransportProtocolVersion_V5);
        EXPECT_EQ(GetHighestSupportedProtocolVersion(v6Req), kWiFiPAFTransportProtocolVersion_V1);
    }

    SetProtoMode(PaftpProtoMode::kFreeAck);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v4Req), kWiFiPAFTransportProtocolVersion_V1);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v5Req), kWiFiPAFTransportProtocolVersion_V1);
    EXPECT_EQ(GetHighestSupportedProtocolVersion(v6Req), kWiFiPAFTransportProtocolVersion_V6FreeAck);

    SetProtoMode(PaftpProtoMode::kV4);
}

#if CHIP_SYSTEM_CONFIG_USE_SOCKETS
// The two-peer tests drive timers through System::LayerSelectLoop, as ReceiveConnectionTimerTimeout does.

TEST_F(TestWiFiPAFLayer, TwoPeerV4Exchange)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV4));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    ASSERT_TRUE(IsConnected(mPub));
    EXPECT_EQ(Version(mSub), kWiFiPAFTransportProtocolVersion_V1);
    EXPECT_EQ(Version(mPub), kWiFiPAFTransportProtocolVersion_V1);

    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    EXPECT_EQ(mRxByPub.size(), 1u);
    EXPECT_SUCCESS(SendMsg(mPub, kTestPacketLength));
    EXPECT_EQ(mRxBySub.size(), 1u);

    AdvanceMs(10000);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_TRUE(IsConnected(mPub));
    EXPECT_SUCCESS(mFirstError);
}

// Version 5: a lost data packet is retransmitted when the retransmission timer expires, 3 to 3.75 s after it was sent,
// with the same bytes; every version 5 packet carries the Ack Number field; the handshake response is never retransmitted.
TEST_F(TestWiFiPAFLayer, LostDataPacketRetransmittedByTimer)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    ASSERT_TRUE(IsConnected(mPub));
    EXPECT_EQ(Version(mSub), kWiFiPAFTransportProtocolVersion_V5);
    EXPECT_EQ(Version(mPub), kWiFiPAFTransportProtocolVersion_V5);

    bool dropped = false;
    mFate        = [&dropped](const SentFrame & f) {
        if (f.fromSub && f.IsData() && !dropped)
        {
            dropped = true;
            return Fate::kDrop;
        }
        return Fate::kDeliver;
    };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    AdvanceMs(2990);
    EXPECT_TRUE(mRxByPub.empty());
    AdvanceMs(770);
    EXPECT_EQ(mRxByPub.size(), 1u);

    auto data = Frames(true, &SentFrame::IsData);
    ASSERT_EQ(data.size(), 2u);
    EXPECT_EQ(data[0]->ack, 0); // the handshake response
    EXPECT_EQ(data[1]->bytes, data[0]->bytes);
    EXPECT_GE(data[1]->atMs - data[0]->atMs, 3000u);
    EXPECT_LE(data[1]->atMs - data[0]->atMs, 3750u + kStepMs);

    AdvanceMs(10000);
    EXPECT_EQ(Frames(true, &SentFrame::IsData).size(), 2u);
    EXPECT_EQ(Frames(false, &SentFrame::IsHandshake).size(), 1u);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_TRUE(IsConnected(mPub));
    EXPECT_SUCCESS(mFirstError);
}

// Version 5: a stand-alone ack is a stored packet like any other, so a lost one is recovered when its sender
// retransmits it; the duplicate data packet the other peer retransmits meanwhile is discarded.
TEST_F(TestWiFiPAFLayer, LostStandAloneAckRetransmitted)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));

    bool dropped = false;
    mFate        = [&dropped](const SentFrame & f) {
        if (!f.fromSub && f.IsStandAloneAck() && !dropped)
        {
            dropped = true;
            return Fate::kDrop;
        }
        return Fate::kDeliver;
    };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    EXPECT_EQ(mRxByPub.size(), 1u);
    AdvanceMs(9000);

    auto acks = Frames(false, &SentFrame::IsStandAloneAck);
    ASSERT_GE(acks.size(), 2u);
    EXPECT_EQ(acks[1]->seq, acks[0]->seq);
    EXPECT_GE(acks[1]->atMs - acks[0]->atMs, 3000u);
    EXPECT_LE(acks[1]->atMs - acks[0]->atMs, 3750u + kStepMs);
    EXPECT_EQ(Frames(true, &SentFrame::IsData).size(), 2u);
    EXPECT_EQ(mRxByPub.size(), 1u);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_TRUE(IsConnected(mPub));
    EXPECT_SUCCESS(mFirstError);
}

// A Commissioner offering version 5 repeats a lost handshake request 1 to 1.25 s later.
TEST_F(TestWiFiPAFLayer, LostHandshakeRequestRepeated)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    bool dropped = false;
    mFate        = [&dropped](const SentFrame & f) {
        if (f.fromSub && f.IsHandshake() && !dropped)
        {
            dropped = true;
            return Fate::kDrop;
        }
        return Fate::kDeliver;
    };
    Connect();
    AdvanceMs(990);
    EXPECT_FALSE(IsConnected(mSub));
    AdvanceMs(270);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_TRUE(IsConnected(mPub));

    auto requests = Frames(true, &SentFrame::IsHandshake);
    ASSERT_EQ(requests.size(), 2u);
    EXPECT_EQ(requests[1]->bytes, requests[0]->bytes);
    EXPECT_GE(requests[1]->atMs - requests[0]->atMs, 1000u);
    EXPECT_LE(requests[1]->atMs - requests[0]->atMs, 1250u + kStepMs);
}

// A device that supports version 5 answers a repeated handshake request again while it has received nothing else,
// which recovers a lost handshake response.
TEST_F(TestWiFiPAFLayer, LostHandshakeResponseAnsweredAgain)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    bool dropped = false;
    mFate        = [&dropped](const SentFrame & f) {
        if (!f.fromSub && f.IsHandshake() && !dropped)
        {
            dropped = true;
            return Fate::kDrop;
        }
        return Fate::kDeliver;
    };
    Connect();
    EXPECT_FALSE(IsConnected(mSub));
    AdvanceMs(1260);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_EQ(Frames(false, &SentFrame::IsHandshake).size(), 2u);
    EXPECT_EQ(Version(mSub), kWiFiPAFTransportProtocolVersion_V5);

    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    EXPECT_EQ(mRxByPub.size(), 1u);
    EXPECT_SUCCESS(mFirstError);
}

// Once the device has received a packet other than a handshake packet, it no longer answers a handshake request.
TEST_F(TestWiFiPAFLayer, RepeatedRequestAfterDataNotAnswered)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    Connect();
    ASSERT_TRUE(IsConnected(mPub));
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    EXPECT_EQ(mRxByPub.size(), 1u);

    auto requests = Frames(true, &SentFrame::IsHandshake);
    ASSERT_EQ(requests.size(), 1u);
    const std::vector<uint8_t> request = requests[0]->bytes;
    EXPECT_SUCCESS(mPub->Receive(System::PacketBufferHandle::NewWithData(request.data(), request.size())));
    Pump();
    EXPECT_EQ(Frames(false, &SentFrame::IsHandshake).size(), 1u);
    EXPECT_TRUE(IsConnected(mPub));
}

// Version 5 sessions survive 24 s in which every packet is lost: the next retransmission after the gap is delivered
// within the 30 s acknowledgement timeout.
TEST_F(TestWiFiPAFLayer, Absence24sRecovered)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    bool absent = true;
    mFate       = [&absent](const SentFrame &) { return absent ? Fate::kDrop : Fate::kDeliver; };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    AdvanceMs(24000);
    EXPECT_TRUE(mRxByPub.empty());
    absent = false;
    AdvanceMs(4000);
    EXPECT_EQ(mRxByPub.size(), 1u);
    AdvanceMs(10000);
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_TRUE(IsConnected(mPub));
    EXPECT_SUCCESS(mFirstError);
}

TEST_F(TestWiFiPAFLayer, Absence31sClosesSession)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    mFate = [](const SentFrame &) { return Fate::kDrop; };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    AdvanceMs(29900);
    EXPECT_TRUE(IsConnected(mSub));
    AdvanceMs(1100);
    EXPECT_FALSE(IsOpen(mSub));
    EXPECT_FALSE(IsOpen(mPub));
    EXPECT_TRUE(mRxByPub.empty());
}

// Mode 2: a packet received from the peer shows it is on the channel, so a packet unacknowledged for 0.5 s or more
// is retransmitted at once. Mode 1 waits for the retransmission timer.
TEST_F(TestWiFiPAFLayer, ReceivedPacketTriggersRetransmission)
{
    for (PaftpProtoMode mode : { PaftpProtoMode::kV5Triggered, PaftpProtoMode::kV5Timer })
    {
        ASSERT_TRUE(StartTwoPeer(mode));
        Connect();
        ASSERT_TRUE(IsConnected(mSub));
        bool dropped = false;
        mFate        = [&dropped](const SentFrame & f) {
            if (f.fromSub && f.IsData() && !dropped)
            {
                dropped = true;
                return Fate::kDrop;
            }
            return Fate::kDeliver;
        };
        EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
        AdvanceMs(600);
        EXPECT_SUCCESS(SendMsg(mPub, kTestPacketLength));
        EXPECT_EQ(mRxBySub.size(), 1u);
        if (mode == PaftpProtoMode::kV5Triggered)
        {
            EXPECT_EQ(mRxByPub.size(), 1u);
            auto data = Frames(true, &SentFrame::IsData);
            ASSERT_EQ(data.size(), 2u);
            EXPECT_EQ(data[1]->atMs - data[0]->atMs, 600u);
            EXPECT_EQ(data[1]->ack, 1); // rewritten to the packet just received
        }
        else
        {
            EXPECT_TRUE(mRxByPub.empty());
        }
        EXPECT_SUCCESS(mFirstError);
        StopTwoPeer();
    }
}

// Version 5 treats a stored packet the platform fails to send as a lost packet, whether the failure is reported in the
// send confirmation or by the send call itself; version 4 closes the session.
TEST_F(TestWiFiPAFLayer, PlatformSendFailure)
{
    for (Fate failure : { Fate::kFailOnPlatform, Fate::kRefuse })
    {
        for (PaftpProtoMode mode : { PaftpProtoMode::kV5Timer, PaftpProtoMode::kV4 })
        {
            ASSERT_TRUE(StartTwoPeer(mode));
            Connect();
            ASSERT_TRUE(IsConnected(mSub));
            bool failed = false;
            mFate       = [&failed, failure](const SentFrame & f) {
                if (f.fromSub && f.IsData() && !failed)
                {
                    failed = true;
                    return failure;
                }
                return Fate::kDeliver;
            };
            const CHIP_ERROR sendErr = SendMsg(mSub, kTestPacketLength);
            if (mode == PaftpProtoMode::kV4)
            {
                EXPECT_FALSE(IsOpen(mSub));
            }
            else
            {
                EXPECT_SUCCESS(sendErr);
                EXPECT_TRUE(IsConnected(mSub));
                AdvanceMs(3760);
                EXPECT_EQ(mRxByPub.size(), 1u);
                EXPECT_SUCCESS(mFirstError);
            }
            StopTwoPeer();
        }
    }
}

// A handshake response the platform refuses is not in the retransmission store, so the device closes the session as
// version 4 does, and never sends the stashed response later as data.
TEST_F(TestWiFiPAFLayer, RefusedHandshakeResponseClosesDevice)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    mFate = [](const SentFrame & f) { return (!f.fromSub && f.IsHandshake()) ? Fate::kRefuse : Fate::kDeliver; };
    Connect();
    EXPECT_FALSE(IsOpen(mPub));
    EXPECT_FALSE(IsConnected(mSub));
    AdvanceMs(3000);
    EXPECT_TRUE(Frames(false, &SentFrame::IsData).empty());
}

// A Commissioner closes the session when a version 5 handshake response selects a window above 127; a version 4
// response with the same window is accepted and clamped to the local maximum, as before.
TEST_F(TestWiFiPAFLayer, Version5WindowAbove127ClosesCommissioner)
{
    for (uint8_t version : { kWiFiPAFTransportProtocolVersion_V5, kWiFiPAFTransportProtocolVersion_V1 })
    {
        ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
        mFate = [](const SentFrame & f) { return (!f.fromSub && f.IsHandshake()) ? Fate::kDrop : Fate::kDeliver; };
        Connect();
        ASSERT_FALSE(IsConnected(mSub));

        auto rsp = System::PacketBufferHandle::New(100);
        ASSERT_FALSE(rsp.IsNull());
        PAFTransportCapabilitiesResponseMessage msg{};
        msg.mSelectedProtocolVersion = version;
        msg.mFragmentSize            = CHIP_PAF_DEFAULT_MTU;
        msg.mWindowSize              = 200;
        ASSERT_SUCCESS(msg.Encode(rsp));
        const CHIP_ERROR err = mSub->Receive(std::move(rsp));
        if (version == kWiFiPAFTransportProtocolVersion_V5)
        {
            EXPECT_NE(err, CHIP_NO_ERROR);
            EXPECT_FALSE(IsOpen(mSub));
        }
        else
        {
            EXPECT_SUCCESS(err);
            ASSERT_TRUE(IsConnected(mSub));
            EXPECT_EQ(WindowMax(mSub), PAF_MAX_RECEIVE_WINDOW_SIZE);
        }
        StopTwoPeer();
    }
}

// Mode 2: a duplicate shows the peer is on the channel, so it triggers the retransmission of a lost packet just as a new
// packet does. Here the device's stand-alone ack is lost; the Commissioner's timer copy of its data arrives as a
// duplicate, and the device resends the ack at once. Mode 1 waits for the device's own timer.
TEST_F(TestWiFiPAFLayer, DuplicateTriggersRetransmission)
{
    for (PaftpProtoMode mode : { PaftpProtoMode::kV5Triggered, PaftpProtoMode::kV5Timer })
    {
        ASSERT_TRUE(StartTwoPeer(mode));
        Connect();
        ASSERT_TRUE(IsConnected(mSub));
        bool dropped = false;
        mFate        = [&dropped](const SentFrame & f) {
            if (!f.fromSub && f.IsStandAloneAck() && !dropped)
            {
                dropped = true;
                return Fate::kDrop;
            }
            return Fate::kDeliver;
        };
        EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
        EXPECT_EQ(mRxByPub.size(), 1u);
        AdvanceMs(3760);

        auto data = Frames(true, &SentFrame::IsData);
        auto acks = Frames(false, &SentFrame::IsStandAloneAck);
        ASSERT_EQ(data.size(), 2u);
        ASSERT_GE(acks.size(), 1u);
        if (mode == PaftpProtoMode::kV5Triggered)
        {
            ASSERT_EQ(acks.size(), 2u);
            EXPECT_EQ(acks[1]->seq, acks[0]->seq);
            EXPECT_EQ(acks[1]->atMs, data[1]->atMs);
        }
        else
        {
            EXPECT_EQ(acks.size(), 1u);
        }
        EXPECT_EQ(mRxByPub.size(), 1u);
        EXPECT_SUCCESS(mFirstError);
        StopTwoPeer();
    }
}

// The version is negotiated per session: a Commissioner offering 5 and 4 with a version 4 device, and a version 4
// Commissioner with a device that supports 5, both use version 4 and exchange data.
TEST_F(TestWiFiPAFLayer, VersionNegotiatedAcrossModes)
{
    const PaftpProtoMode pairs[][2] = { { PaftpProtoMode::kV5Timer, PaftpProtoMode::kV4 },
                                        { PaftpProtoMode::kV4, PaftpProtoMode::kV5Triggered } };
    for (const auto & pair : pairs)
    {
        ASSERT_TRUE(StartTwoPeer(pair[0]));
        ASSERT_SUCCESS(mSub->StartConnect());
        SetProtoMode(pair[1]);
        Pump();
        ASSERT_TRUE(IsConnected(mSub));
        ASSERT_TRUE(IsConnected(mPub));
        EXPECT_EQ(Version(mSub), kWiFiPAFTransportProtocolVersion_V1);
        EXPECT_EQ(Version(mPub), kWiFiPAFTransportProtocolVersion_V1);
        EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
        EXPECT_SUCCESS(SendMsg(mPub, kTestPacketLength));
        EXPECT_EQ(mRxByPub.size(), 1u);
        EXPECT_EQ(mRxBySub.size(), 1u);
        AdvanceMs(10000);
        EXPECT_TRUE(IsConnected(mSub));
        EXPECT_EQ(Frames(true, &SentFrame::IsHandshake).size(), 1u);
        EXPECT_SUCCESS(mFirstError);
        StopTwoPeer();
    }
}

// Closing an end point stops its handshake and data retransmission timers.
TEST_F(TestWiFiPAFLayer, CloseStopsRetransmissionTimers)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Triggered));
    mFate = [](const SentFrame & f) { return f.IsHandshake() ? Fate::kDrop : Fate::kDeliver; };
    Connect();
    AdvanceMs(1500);
    ASSERT_GE(Frames(true, &SentFrame::IsHandshake).size(), 2u);
    CloseEp(mSub);
    size_t sent = mSent.size();
    AdvanceMs(5000);
    EXPECT_EQ(mSent.size(), sent);
    StopTwoPeer();

    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Triggered));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    mFate = [](const SentFrame & f) { return f.fromSub ? Fate::kDrop : Fate::kDeliver; };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    AdvanceMs(4000);
    ASSERT_GE(Frames(true, &SentFrame::IsData).size(), 2u);
    CloseEp(mSub);
    CloseEp(mPub);
    sent = mSent.size();
    AdvanceMs(10000);
    EXPECT_EQ(mSent.size(), sent);
}

// Fault injection on the device (CHIP_PAFTP_FAULT), driven through the layer's receive entry point as the platform
// does: "hsreq" drops the first handshake request, which version 5 recovers by repeating it; "connect" drops the
// first packet after ConnectNetwork starts, which the sender retransmits.
TEST_F(TestWiFiPAFLayer, FaultInjectionDropsOnePacket)
{
    for (PaftpFault fault : { PaftpFault::kDropFirstHandshakeRequest, PaftpFault::kDropFirstPacketAfterConnectNetwork })
    {
        ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
        SetFault(fault);
        mRouteThroughLayer = true;
        Connect();
        if (fault == PaftpFault::kDropFirstHandshakeRequest)
        {
            EXPECT_FALSE(IsConnected(mSub));
            AdvanceMs(1260);
            EXPECT_EQ(Frames(true, &SentFrame::IsHandshake).size(), 2u);
        }
        ASSERT_TRUE(IsConnected(mSub));
        if (fault == PaftpFault::kDropFirstPacketAfterConnectNetwork)
        {
            OnConnectNetworkStarted();
            EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
            EXPECT_TRUE(mRxByPub.empty());
            AdvanceMs(3760);
        }
        else
        {
            EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
        }
        EXPECT_EQ(mRxByPub.size(), 1u);
        EXPECT_SUCCESS(mFirstError);
        StopTwoPeer();
    }

    // "connect" drops only a packet of a session, never the handshake request of a later one.
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kV5Timer));
    SetFault(PaftpFault::kDropFirstPacketAfterConnectNetwork);
    mRouteThroughLayer = true;
    OnConnectNetworkStarted();
    Connect();
    EXPECT_TRUE(IsConnected(mSub));
    EXPECT_EQ(Frames(true, &SentFrame::IsHandshake).size(), 1u);
}

// Mode 3 (version 6, free acks) uses a 1 to 1.25 s retransmission interval; its other changes are not built yet.
TEST_F(TestWiFiPAFLayer, FreeAckModeRetransmitsAfterOneSecond)
{
    ASSERT_TRUE(StartTwoPeer(PaftpProtoMode::kFreeAck));
    Connect();
    ASSERT_TRUE(IsConnected(mSub));
    EXPECT_EQ(Version(mSub), kWiFiPAFTransportProtocolVersion_V6FreeAck);
    bool dropped = false;
    mFate        = [&dropped](const SentFrame & f) {
        if (f.fromSub && f.IsData() && !dropped)
        {
            dropped = true;
            return Fate::kDrop;
        }
        return Fate::kDeliver;
    };
    EXPECT_SUCCESS(SendMsg(mSub, kTestPacketLength));
    AdvanceMs(990);
    EXPECT_TRUE(mRxByPub.empty());
    AdvanceMs(270);
    EXPECT_EQ(mRxByPub.size(), 1u);
}
#endif // CHIP_SYSTEM_CONFIG_USE_SOCKETS

}; // namespace WiFiPAF
}; // namespace chip
