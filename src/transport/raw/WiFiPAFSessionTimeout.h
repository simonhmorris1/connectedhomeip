/*
 *
 *    Copyright (c) 2026 Project CHIP Authors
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

#pragma once

#include <system/SystemClock.h>

namespace chip {
namespace Transport {

/**
 * PAFTP prototype: how long the session layer waits for PAFTP to deliver a message sent over Wi-Fi PAF. The session
 * layer adds it to its response timeouts, as it adds BTP_ACK_TIMEOUT_MS for BLE. The default, zero, adds nothing,
 * as on master. WiFiPAFBase::Init() sets it from the PAFTP protocol mode, because a version 5 peer retransmits a lost
 * packet only after 3 seconds, later than the 2 seconds PASE waits otherwise.
 */
System::Clock::Milliseconds32 GetWiFiPAFSessionAckTimeout();
void SetWiFiPAFSessionAckTimeout(System::Clock::Milliseconds32 timeout);

} // namespace Transport
} // namespace chip
