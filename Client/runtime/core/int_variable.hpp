// The number of one of the game's int console variables, to write it where the console refuses.
//
// A variable registered with VF_CHEAT asks the console before a Set and the console says no. The
// game's int variables keep a pointer to their number, and their GetIVal (ICVar slot 2) reads it:
// "mov rax, [rcx + offset]; mov eax, [rax]; ret", whose offset says where that pointer is.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kcds::runtime {

// The int an int variable keeps its value in, read from its GetIVal's code; null for another
// kind of variable.
inline int* int_variable_value(void* variable) {
  constexpr std::size_t kGetInt = 2;
  auto** table = *static_cast<void***>(variable);
  const auto* code = static_cast<const std::uint8_t*>(table[kGetInt]);
  const bool reads_pointer = code[0] == 0x48 && code[1] == 0x8B && code[2] == 0x41 &&
                             code[4] == 0x8B && code[5] == 0x00 && code[6] == 0xC3;
  if (!reads_pointer) {
    return nullptr;
  }
  return *reinterpret_cast<int**>(static_cast<std::uint8_t*>(variable) + code[3]);
}

}  // namespace kcds::runtime
