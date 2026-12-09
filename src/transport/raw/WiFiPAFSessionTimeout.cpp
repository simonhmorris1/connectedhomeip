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

#include <transport/raw/WiFiPAFSessionTimeout.h>

namespace chip {
namespace Transport {

namespace {
System::Clock::Milliseconds32 sWiFiPAFSessionAckTimeout = System::Clock::Milliseconds32(0);
} // namespace

System::Clock::Milliseconds32 GetWiFiPAFSessionAckTimeout()
{
    return sWiFiPAFSessionAckTimeout;
}

void SetWiFiPAFSessionAckTimeout(System::Clock::Milliseconds32 timeout)
{
    sWiFiPAFSessionAckTimeout = timeout;
}

} // namespace Transport
} // namespace chip
