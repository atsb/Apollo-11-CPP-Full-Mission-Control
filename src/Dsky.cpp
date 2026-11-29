#include "Dsky.h"
#include <stdexcept>

namespace apollo
{
void Display::update(ChannelWord word)
{
    if (word.channel == 011)
    {
        indicators_ = word.value;
    }
    if (word.channel != 010)
    {
        return;
    }
    const unsigned relay = word.value >> 11;
    if (relay == 12)
    {
        lamps_ = word.value & 03777;
        return;
    }
    if (relay < 1 || relay > 11)
    {
        return;
    }

    const auto digit = [](unsigned code)
    {
        constexpr std::array<unsigned, 10> codes{025, 003, 031, 033, 017, 036, 034, 023, 035, 037};
        if (!code)
        {
            return ' ';
        }
        for (unsigned i = 0; i < codes.size(); ++i)
        {
            if (codes[i] == code)
            {
                return static_cast<char>('0' + i);
            }
        }
        return '?';
    };
    // Relay eight has one digit. Relay three straddles registers two and three.
    constexpr std::array<int, 12> left_index{-1, 19, 17, 15, 13, 11, 9, 7, -1, 4, 2, 0};
    constexpr std::array<int, 12> right_index{-1, 20, 18, 16, 14, 12, 10, 8, 6, 5, 3, 1};
    if (left_index[relay] >= 0)
    {
        digits_[left_index[relay]] = digit((word.value >> 5) & 037);
    }
    digits_[right_index[relay]] = digit(word.value & 037);

    // Relays 7/6, 5/4 and 2/1 control independent positive and negative signs.
    constexpr std::array<int, 8> sign_row{-1, 2, 2, -1, 1, 1, 0, 0};
    if (relay < sign_row.size() && sign_row[relay] >= 0)
    {
        const unsigned bit = (relay == 7 || relay == 5 || relay == 2) ? 1 : 2;
        auto& state = signs_[sign_row[relay]];
        state = (state & ~bit) | ((word.value & 02000) ? bit : 0);
    }
}
char Display::sign(unsigned row) const
{
    constexpr std::array<char, 4> signs{' ', '+', '-', '?'};
    return signs[signs_.at(row)];
}

unsigned key_code(char key)
{
    if (key >= '1' && key <= '9')
    {
        return static_cast<unsigned>(key - '0');
    }
    switch (key)
    {
    case '0':
        return 020;
    case 'V':
        return 021;
    case 'R':
        return 022;
    case 'K':
        return 031;
    case '+':
        return 032;
    case '-':
        return 033;
    case 'E':
        return 034;
    case 'C':
        return 036;
    case 'N':
        return 037;
    default:
        throw std::invalid_argument("Use digits, V, N, E, C, K, R, + or -.");
    }
}
} // namespace apollo
