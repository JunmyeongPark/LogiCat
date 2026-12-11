// Copyright 2022 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Darby Lim

#include "turtlebot3_manipulation_hardware/dynamixel_sdk_wrapper.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
DynamixelSDKWrapper::DynamixelSDKWrapper(const uint8_t & id)
: id_(id)
{
}

DynamixelSDKWrapper::~DynamixelSDKWrapper()
{
  if (port_handler_) {
    port_handler_->closePort();
    delete port_handler_;
  }
}

inline void error_print(const char * log)
{
  std::cerr << "\033[1;31m[ERROR] [DynamixelSDKWrapper] " << log << "\033[0m" << std::endl;
}

bool DynamixelSDKWrapper::open_port(const std::string & usb_port)
{
  port_handler_ = dynamixel::PortHandler::getPortHandler(usb_port.c_str());
  return port_handler_->openPort();
}

bool DynamixelSDKWrapper::set_baud_rate(const uint32_t & baud_rate)
{
  packet_handler_ = dynamixel::PacketHandler::getPacketHandler(2.0);
  return port_handler_->setBaudRate(baud_rate);
}

uint16_t DynamixelSDKWrapper::ping()
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;

  uint16_t model_number = 0;
  dxl_comm_result = packet_handler_->ping(port_handler_, id_, &model_number, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS) {
    error_print(packet_handler_->getTxRxResult(dxl_comm_result));
  } else if (dxl_error != 0) {
    error_print(packet_handler_->getRxPacketError(dxl_error));
  }

  return model_number;
}

// OpenCR (turtlebot3_manipulation firmware) answers in ~35 ms on pa01 (2026-12-10), just past the SDK's own reply
// wait for a short packet (2 x 16 ms latency timer + 2 ms): the late reply then landed in the next transaction, and
// a read reply landing in writeTxRx's 11-byte stack buffer was a "stack smashing" crash. So every transaction drops
// what is left on the port first, waits up to kReplyTimeoutMs for its own reply, receives into a full-size buffer,
// and is tried up to kAttempts times.
namespace
{
constexpr double kReplyTimeoutMs = 100.0;
constexpr int kAttempts = 3;
constexpr size_t kRxMax = 1024;   // >= RXPACKET_MAX_LEN of the SDK
constexpr size_t kPktId = 4;
constexpr size_t kPktError = 8;
}  // namespace

bool DynamixelSDKWrapper::read(
  const uint16_t & address,
  const uint16_t & length,
  uint8_t * data)
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;
  for (int attempt = 0; attempt < kAttempts; ++attempt) {
    port_handler_->clearPort();
    dxl_error = 0;
    dxl_comm_result = packet_handler_->readTx(port_handler_, id_, address, length);
    if (dxl_comm_result == COMM_SUCCESS) {
      port_handler_->setPacketTimeout(kReplyTimeoutMs);
      dxl_comm_result = packet_handler_->readRx(port_handler_, id_, length, data, &dxl_error);
    }
    if (dxl_comm_result == COMM_SUCCESS && dxl_error == 0) {
      return true;
    }
  }

  std::cerr << "\033[1;31m[ERROR] [DynamixelSDKWrapper] read addr " << address << " len " << length << ": "
            << (dxl_comm_result != COMM_SUCCESS ? packet_handler_->getTxRxResult(dxl_comm_result) :
                packet_handler_->getRxPacketError(dxl_error))
            << " (result " << dxl_comm_result << ", " << kAttempts << " tries)\033[0m" << std::endl;
  return false;
}

uint8_t DynamixelSDKWrapper::read_byte(const uint16_t & address)
{
  uint8_t data[1]{};
  this->read(address, 1, &data[0]);

  return data[0];
}

bool DynamixelSDKWrapper::write(
  const uint16_t & address,
  const uint16_t & length,
  uint8_t * data,
  int attempts)
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;
  std::vector<uint8_t> rx(kRxMax, 0);
  for (int attempt = 0; attempt < attempts; ++attempt) {
    port_handler_->clearPort();
    dxl_error = 0;
    dxl_comm_result = packet_handler_->writeTxOnly(port_handler_, id_, address, length, data);
    if (dxl_comm_result == COMM_SUCCESS) {
      port_handler_->setPacketTimeout(kReplyTimeoutMs);
      do {
        dxl_comm_result = packet_handler_->rxPacket(port_handler_, rx.data());
      } while (dxl_comm_result == COMM_SUCCESS && rx[kPktId] != id_);
      if (dxl_comm_result == COMM_SUCCESS) {
        dxl_error = rx[kPktError];
      }
    }
    if (dxl_comm_result == COMM_SUCCESS && dxl_error == 0) {
      return true;
    }
  }

  std::cerr << "\033[1;31m[ERROR] [DynamixelSDKWrapper] write addr " << address << " len " << length << ": "
            << (dxl_comm_result != COMM_SUCCESS ? packet_handler_->getTxRxResult(dxl_comm_result) :
                packet_handler_->getRxPacketError(dxl_error))
            << " (result " << dxl_comm_result << ", " << attempts << " tries)\033[0m" << std::endl;
  return false;
}

bool DynamixelSDKWrapper::write_byte(const uint16_t & address, uint8_t data, int attempts)
{
  uint8_t * data_ptr = &data;
  return this->write(address, 1, &data_ptr[0], attempts);
}
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis
