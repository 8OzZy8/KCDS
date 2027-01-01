#include "int_variable.hpp"

#include <cstdint>

#include "kcd2s/testkit.hpp"

namespace {

using kcds::runtime::int_variable_value;

struct FakeVar {
  void** vtable;
  int* storage;
  int* second_storage;
};

struct RawVar {
  void** vtable;
  std::uint8_t bytes[160];
};

}  // namespace

KCD2S_TEST(int_variable, null_variable_vtable_and_slot_return_null) {
  KCD2S_CHECK(int_variable_value(nullptr) == nullptr);

  FakeVar no_table{nullptr, nullptr, nullptr};
  KCD2S_CHECK(int_variable_value(&no_table) == nullptr);

  void* null_slot_table[3] = {nullptr, nullptr, nullptr};
  FakeVar no_slot{null_slot_table, nullptr, nullptr};
  KCD2S_CHECK(int_variable_value(&no_slot) == nullptr);
}

KCD2S_TEST(int_variable, valid_aligned_disp8_returns_non_null_storage) {
  int value = 42;
  std::uint8_t code_8[7] = {0x48, 0x8B, 0x41, 0x08, 0x8B, 0x00, 0xC3};
  void* table_8[3] = {nullptr, nullptr, code_8};
  FakeVar var{table_8, &value, nullptr};
  KCD2S_CHECK_EQ(int_variable_value(&var), &value);

  int second = 7;
  std::uint8_t code_16[7] = {0x48, 0x8B, 0x41, 0x10, 0x8B, 0x00, 0xC3};
  void* table_16[3] = {nullptr, nullptr, code_16};
  FakeVar var_16{table_16, &value, &second};
  KCD2S_CHECK_EQ(int_variable_value(&var_16), &second);
}

KCD2S_TEST(int_variable, null_storage_pointer_returns_null) {
  std::uint8_t code[7] = {0x48, 0x8B, 0x41, 0x08, 0x8B, 0x00, 0xC3};
  void* table[3] = {nullptr, nullptr, code};
  FakeVar var{table, nullptr, nullptr};
  KCD2S_CHECK(int_variable_value(&var) == nullptr);
}

KCD2S_TEST(int_variable, rejects_negative_zero_and_unaligned_disp8) {
  // 0x80 (-128), 0xF8 (-8), 0xFF (-1), 0x00 (vtable slot), 0x04 (< 8), 0x0C (unaligned).
  const std::uint8_t bad_disps[] = {0x80, 0xF8, 0xFF, 0x00, 0x04, 0x0C, 0x12};
  int sentinel = 99;
  RawVar var{};
  // Fill every 8-byte slot in bytes with &sentinel so an unchecked offset would appear valid.
  for (std::size_t off = 0; off + sizeof(int*) <= sizeof(var.bytes); off += sizeof(int*)) {
    *reinterpret_cast<int**>(var.bytes + off) = &sentinel;
  }
  for (const std::uint8_t disp : bad_disps) {
    std::uint8_t code[7] = {0x48, 0x8B, 0x41, disp, 0x8B, 0x00, 0xC3};
    void* table[3] = {nullptr, nullptr, code};
    var.vtable = table;
    KCD2S_CHECK(int_variable_value(&var) == nullptr);
  }
}

KCD2S_TEST(int_variable, rejects_non_matching_opcode) {
  int value = 1;
  std::uint8_t code[7] = {0xE9, 0x00, 0x00, 0x08, 0x8B, 0x00, 0xC3};
  void* table[3] = {nullptr, nullptr, code};
  FakeVar var{table, &value, nullptr};
  KCD2S_CHECK(int_variable_value(&var) == nullptr);
}
