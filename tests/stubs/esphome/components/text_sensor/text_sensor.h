#pragma once
#include <string>
namespace esphome { namespace text_sensor {
class TextSensor {
 public:
  std::string state;
  void set_name(const std::string &) {}
  void publish_state(const std::string &value) { state = value; }
};
} }
