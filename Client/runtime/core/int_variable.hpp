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
// kind of variable or an unsupported layout.
inline int* int_variable_value(void* variable) {
  constexpr std::size_t kGetInt = 2;
  if (!variable) {
    return nullptr;
  }
  void* const* table = *static_cast<void* const* const*>(variable);
  if (!table) {
    return nullptr;
  }
  const auto* code = static_cast<const std::uint8_t*>(table[kGetInt]);
  if (!code) {
    return nullptr;
  }
  const bool reads_pointer = code[0] == 0x48 && code[1] == 0x8B && code[2] == 0x41 &&
                             code[4] == 0x8B && code[5] == 0x00 && code[6] == 0xC3;
  if (!reads_pointer) {
    return nullptr;
  }
  // x86-64 disp8 is signed; the storage pointer must lie past the vtable and be 8-byte aligned.
  const std::int8_t disp = static_cast<std::int8_t>(code[3]);
  if (disp < 8 || (disp & 7) != 0) {
    return nullptr;
  }
  return *reinterpret_cast<int* const*>(static_cast<std::uint8_t*>(variable) + disp);
}

}  // namespace kcds::runtime
