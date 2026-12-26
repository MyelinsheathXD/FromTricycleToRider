// Copyright 2021 DeepMind Technologies Limited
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

#ifndef MJPC_TRAJECTORY_RECORDER_H_
#define MJPC_TRAJECTORY_RECORDER_H_

#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

namespace mjpc {

class TrajectoryRecorder {
 public:
  void Init(const mjModel* model) {
    if (!model) return;
    state_spec_ = mjSTATE_INTEGRATION;
    state_size_ = mj_stateSize(model, state_spec_);
    buffer_.resize(state_size_);
    frames_.clear();
    replay_index_ = 0;
    is_recording_ = false;
    is_replaying_ = false;
  }

  void StartRecording() {
    is_replaying_ = false;
    frames_.clear();
    is_recording_ = true;
  }

  bool StopRecording(const std::filesystem::path& filepath) {
    is_recording_ = false;
    return SaveToFile(filepath);
  }

  void RecordStep(const mjModel* model, const mjData* data) {
    if (!is_recording_ || state_size_ <= 0) return;
    mj_getState(model, data, buffer_.data(), state_spec_);
    frames_.push_back(buffer_);
  }

  bool StartReplay(const mjModel* model,
                   const std::filesystem::path& filepath) {
    is_recording_ = false;
    if (model && state_size_ <= 0) {
      state_spec_ = mjSTATE_INTEGRATION;
      state_size_ = mj_stateSize(model, state_spec_);
      buffer_.resize(state_size_);
    }
    if (!LoadFromFile(filepath) || frames_.empty()) return false;
    replay_index_ = 0;
    is_replaying_ = true;
    return true;
  }

  void StopReplay() { is_replaying_ = false; }

  bool ApplyReplayStep(const mjModel* model, mjData* data) {
    if (!is_replaying_) return false;
    if (replay_index_ >= frames_.size()) {
      is_replaying_ = false;
      return false;
    }
    mj_setState(model, data, frames_[replay_index_].data(), state_spec_);
    mj_forward(model, data);
    replay_index_++;
    return true;
  }

  bool IsRecording() const { return is_recording_; }
  bool IsReplaying() const { return is_replaying_; }
  size_t FrameCount() const { return frames_.size(); }

 private:
  bool SaveToFile(const std::filesystem::path& filepath) {
    std::ofstream out(filepath, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
      std::printf("[TrajectoryRecorder] ERROR: Could not open '%s' for writing.\n",
                  filepath.string().c_str());
      return false;
    }
    size_t count = frames_.size();
    out.write(reinterpret_cast<const char*>(&state_size_), sizeof(state_size_));
    out.write(reinterpret_cast<const char*>(&count), sizeof(count));
    for (const auto& frame : frames_) {
      out.write(reinterpret_cast<const char*>(frame.data()),
                static_cast<std::streamsize>(state_size_ * sizeof(mjtNum)));
    }
    out.flush();
    if (!out) {
      std::printf("[TrajectoryRecorder] ERROR: Write failed for '%s'.\n",
                  filepath.string().c_str());
      return false;
    }
    return true;
  }

  bool LoadFromFile(const std::filesystem::path& filepath) {
    std::ifstream in(filepath, std::ios::binary);
    if (!in.is_open()) {
      std::printf("[TrajectoryRecorder] ERROR: Could not open '%s' for reading.\n",
                  filepath.string().c_str());
      return false;
    }
    int file_state_size = 0;
    size_t count = 0;
    in.read(reinterpret_cast<char*>(&file_state_size), sizeof(file_state_size));
    in.read(reinterpret_cast<char*>(&count), sizeof(count));
    if (!in) {
      std::printf("[TrajectoryRecorder] ERROR: File '%s' is empty or truncated.\n",
                  filepath.string().c_str());
      return false;
    }
    if (file_state_size != state_size_) {
      std::printf(
          "[TrajectoryRecorder] ERROR: State size mismatch (file=%d, current "
          "model=%d).\n",
          file_state_size, state_size_);
      return false;
    }
    if (count == 0) {
      std::printf("[TrajectoryRecorder] ERROR: File '%s' contains 0 frames.\n",
                  filepath.string().c_str());
      return false;
    }

    frames_.assign(count, std::vector<mjtNum>(state_size_));
    for (size_t i = 0; i < count; ++i) {
      in.read(reinterpret_cast<char*>(frames_[i].data()),
              static_cast<std::streamsize>(state_size_ * sizeof(mjtNum)));
      if (!in) {
        std::printf(
            "[TrajectoryRecorder] ERROR: Truncated frame %zu/%zu in '%s'.\n",
            i, count, filepath.string().c_str());
        frames_.clear();
        return false;
      }
    }
    return true;
  }

  unsigned int state_spec_ = mjSTATE_INTEGRATION;
  int state_size_ = 0;
  bool is_recording_ = false;
  bool is_replaying_ = false;
  size_t replay_index_ = 0;
  std::vector<mjtNum> buffer_;
  std::vector<std::vector<mjtNum>> frames_;
};

}  // namespace mjpc

#endif  // MJPC_TRAJECTORY_RECORDER_H_
