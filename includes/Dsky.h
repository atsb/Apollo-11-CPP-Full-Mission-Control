#pragma once

#include <array>
#include <string_view>

namespace apollo
{
struct ChannelWord
{
    unsigned channel{};
    unsigned value{};
};
class Display
{
  public:
    void update(ChannelWord word);
    std::string_view digits() const
    {
        return {digits_.data(), digits_.size()};
    }
    char sign(unsigned row) const;
    unsigned indicators() const
    {
        return indicators_;
    }
    unsigned lamps() const
    {
        return lamps_;
    }

  private:
    friend class FlightComputer;
    std::array<char, 21> digits_ = []
    {
        std::array<char, 21> value{};
        value.fill(' ');
        return value;
    }();
    std::array<unsigned, 3> signs_{};
    unsigned indicators_{};
    unsigned lamps_{};
};
unsigned key_code(char key);
} // namespace apollo
