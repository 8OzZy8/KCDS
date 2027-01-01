#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "worn_pieces.hpp"

#include <windows.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "../../files/stored_zip.hpp"
#include "../cut/skin_rewrite.hpp"
#include "body_fit.hpp"
#include "kcd2s/bridge/sigscan.hpp"
#include "piece_fit.hpp"
#include "undrawn_parts.hpp"
#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit::pieces {
namespace {

constexpr char kBodyType[] = ".?AVC_Body@clothing@entitymodule@wh@@";
constexpr char kClothingType[] = ".?AVC_Clothing@clothing@entitymodule@wh@@";
constexpr char kSkinElementType[] = ".?AVC_SkinElement@clothing@entitymodule@wh@@";
constexpr char kClothElementType[] = ".?AVC_VClothElement@clothing@entitymodule@wh@@";
constexpr char kJointElementType[] = ".?AVC_JointElement@clothing@entitymodule@wh@@";
constexpr char kClothCountType[] =
    ".?AV?$_Ref_count@VC_VClothElement@clothing@entitymodule@wh@@@std@@";
constexpr char kSkinCountType[] =
    ".?AV?$_Ref_count@VC_SkinElement@clothing@entitymodule@wh@@@std@@";

// C_Component / C_Clothing.
constexpr std::size_t kGender = 24;
constexpr std::size_t kGenderSet = 25;
constexpr std::size_t kFilePath = 32;
constexpr std::size_t kHidingGroups = 40;
constexpr std::size_t kElementsBegin = 80;
constexpr std::size_t kElementsEnd = 88;
constexpr std::size_t kCloneSlot = 1;
// std::set as the game's compiler lays it out: the head node, whose parent is the root; a node's
// links, whether it is the head, and its value.
constexpr std::size_t kNodeLeft = 0;
constexpr std::size_t kNodeParent = 8;
constexpr std::size_t kNodeRight = 16;
constexpr std::size_t kNodeIsHead = 25;
constexpr std::size_t kNodeValue = 32;
constexpr std::size_t kGroupName = 8;
// The group a man's tunics and coats hide the waist of his hose with.
constexpr char kHoseWaist[] = "UnderWaistWithoutSplit";
// What a dress hides of the body under it.
constexpr char kDressGroups[] = "FemaleBodyClevage LOD2_Body FemaleBody";
// Their bits on the torso (ClothingHidingGroup.xml; cut/skin_rewrite.hpp has the vertices' side).
constexpr std::uint8_t kDressGroupBits = 0x68;
// C_SkinElement.
constexpr std::size_t kSkinElementSize = 56;
constexpr std::size_t kPart = 8;
constexpr std::size_t kKeepBodyLayer = 17;
constexpr std::size_t kModel = 24;
constexpr std::size_t kModelSet = 32;
constexpr std::size_t kMaterial = 40;
constexpr std::size_t kMaterialSet = 48;
// C_VClothElement: the same as far as its material, then its own.
constexpr std::size_t kClothElementSize = 216;
constexpr std::size_t kSimulation = 56;
constexpr std::size_t kSimulationSet = 64;
constexpr std::size_t kMostRise = 172;
constexpr std::size_t kBlendJoint = 192;
constexpr std::size_t kBlendJointSet = 200;
// C_JointElement: its rotation is a quaternion x, y, z, w; its simulation another object, or none.
constexpr std::size_t kJoint = 16;
constexpr std::size_t kJointSet = 24;
constexpr std::size_t kRotation = 56;
constexpr std::size_t kRotationSet = 72;
constexpr std::size_t kJointSimulation = 80;
constexpr std::size_t kSimulationAxis = 84;
// std::_Ref_count of a skin or cloth element: its vtable, uses, weak uses, the element.
constexpr std::size_t kCountSize = 24;

// The parts refitted: head (helmets, coifs and caps), torso, arms, hands, legs, feet, neck (hoods
// and collars), waist, belt, face (spectacles and wreaths) (equipment_part.xml).
constexpr std::uint32_t kHead = 1;
constexpr std::uint32_t kTorso = 2;
constexpr std::uint32_t kHands = 4;
constexpr std::uint32_t kLegs = 5;
constexpr std::uint32_t kFeet = 6;
constexpr std::uint32_t kNeck = 10;
constexpr std::uint32_t kWaist = 11;
constexpr std::uint32_t kFace = 22;
constexpr std::uint32_t kBodyParts[] = {kHead, kTorso, 3,      kHands, kLegs,
                                        kFeet, kNeck,  kWaist, 12,     kFace};

// The shape that keeps cloth off a thigh reaches 1 cm less far beyond her hose than beyond his, and
// her wider thighs swing farther out in a stride, so the skirts made for him are drawn this much
// wider on her.
constexpr float kSkirtRoom = 0.02f;
// How much farther off her than the skirt under it what hangs from the belt lies.
constexpr float kBeltRoom = 0.02f;

// How much of the looseness of his clothes is left on her. Men's coats of the game stand 33 cm off
// the hips and 19 cm off the waist all round, women's dresses 11 and 8; with this a coat lies
// between the two.
constexpr float kLoose = 0.25f;

// How far above its animated place simulated cloth may get before the game pulls it back (metres;
// MaxAnimDistance, 100 on most pieces). His skeleton holds a skirt off at the hips too, hers only
// at the legs, and after a quick turn a skirt stayed caught behind her thigh.
constexpr float kRise = 0.10f;

constexpr char kCharacters[] = "Objects/characters/";
constexpr char kMaleBody[] = "Objects/characters/humans/male/body/male_body.skin";
constexpr char kFemaleBody[] = "Objects/characters/humans/female/body/female_body_naked.skin";
// The heads of one gender have nearly the same skull, so one stands for all.
constexpr char kMaleHead[] = "Objects/characters/humans/male/head/m_head_008/m_head_008.skin";
constexpr char kFemaleHead[] = "Objects/characters/humans/female/head/f_head_000/f_head_000.skin";
constexpr char kMaleSkeleton[] = "Objects/characters/humans/male/skeleton/male.chr";
constexpr char kFemaleSkeleton[] = "Objects/characters/humans/female/skeleton/female.chr";
// A new fitting gives the cached files a new name.
constexpr char kFitVersion[] = "45";

// ICryPak by byte offset in its vtable: FOpen, FReadRaw, FGetSize, FClose, OpenPacks.
constexpr std::size_t kPakOpen = 288;
constexpr std::size_t kPakRead = 304;
constexpr std::size_t kPakSize = 368;
constexpr std::size_t kPakClose = 440;
constexpr std::size_t kPakOpenPacks = 0x48;
constexpr unsigned kModPakFlags = 0x10400;
constexpr std::size_t kMaxFileBytes = 64 * 1024 * 1024;

Natives natives;
void quiet(const char*, ...) {
}
Logger log_line = quiet;
// Set once every class and native the copies need is found.
bool installed = false;
const void* clothing_vtable = nullptr;
const void* skin_element_vtable = nullptr;
const void* skin_count_vtable = nullptr;
const void* cloth_element_vtable = nullptr;
const void* cloth_count_vtable = nullptr;
const void* joint_element_vtable = nullptr;
void* pak = nullptr;
std::string binding_root;

struct Fitted {
  void* shared[2] = {nullptr, nullptr};
};

// The clothes of one gender on the other: the bodies and skeleton measured, what the fitted files
// are called, and what came out of it.
struct Direction {
  std::uint8_t made_for;
  const char* made_for_body;
  const char* wearer_body;
  const char* made_for_head;
  const char* wearer_head;
  const char* wearer_skeleton;
  const char* prefix;
  const char* wearer_name;
  std::unique_ptr<BodyField> body_field;
  std::vector<Joint> wearer_joints;
  bool body_tried = false;
  // Each piece worn: its fitted copy, or none when it has nothing to fit.
  std::unordered_map<const void*, Fitted> fitted;
};

Direction for_women{
    kMale,          kMaleBody,        kFemaleBody, kMaleHead, kFemaleHead, kFemaleSkeleton,
    "kcds_female_", "a woman's body", nullptr,     {},        false,       {}};
Direction for_men{kFemale,      kFemaleBody,    kMaleBody, kFemaleHead, kMaleHead, kMaleSkeleton,
                  "kcds_male_", "a man's body", nullptr,   {},          false,     {}};
// The copies themselves, which are put on as they are.
std::unordered_set<const void*> copies;

template <class T>
T read(const void* object, std::size_t offset) {
  T value{};
  std::memcpy(&value, static_cast<const std::uint8_t*>(object) + offset, sizeof(value));
  return value;
}

template <class Fn>
Fn slot(void* object, std::size_t offset) {
  return reinterpret_cast<Fn>((*reinterpret_cast<void***>(object))[offset / sizeof(void*)]);
}

const char* text_of(const void* object, std::size_t offset) {
  const char* text = read<const char*>(object, offset);
  return text ? text : "";
}

const void* vtable_of(const char* type) {
  const std::size_t at = kcd2s::bridge::rtti_vtable(
      natives.image, natives.image_size, reinterpret_cast<std::uintptr_t>(natives.image), type);
  return at == kcd2s::bridge::knpos ? nullptr : natives.image + at;
}

bool read_game_file(const std::string& path, std::vector<std::uint8_t>& out) {
  using Open = void*(__fastcall*)(void*, const char*, const char*, unsigned);
  using Read = std::size_t(__fastcall*)(void*, void*, std::size_t, std::size_t, void*);
  using Size = std::size_t(__fastcall*)(void*, void*);
  using Close = int(__fastcall*)(void*, void*);
  void* file = slot<Open>(pak, kPakOpen)(pak, path.c_str(), "rb", 0);
  if (!file) {
    return false;
  }
  const std::size_t size = slot<Size>(pak, kPakSize)(pak, file);
  bool done = false;
  if (size > 0 && size <= kMaxFileBytes) {
    out.resize(size);
    done = slot<Read>(pak, kPakRead)(pak, out.data(), 1, size, file) == size;
  }
  slot<Close>(pak, kPakClose)(pak, file);
  return done;
}

// The two bodies' difference, read and measured once.
const BodyField* field(Direction& direction) {
  if (direction.body_tried) {
    return direction.body_field.get();
  }
  direction.body_tried = true;
  std::vector<std::uint8_t> from_bytes;
  std::vector<std::uint8_t> to_bytes;
  std::vector<std::uint8_t> skeleton_bytes;
  SkinFile from;
  SkinFile to;
  SkinFile skeleton;
  if (!read_game_file(direction.made_for_body, from_bytes) ||
      !read_game_file(direction.wearer_body, to_bytes) ||
      !read_game_file(direction.wearer_skeleton, skeleton_bytes) || !read_skin(from_bytes, from) ||
      !read_skin(to_bytes, to) || !read_skin(skeleton_bytes, skeleton)) {
    log_line("REFIT the game's bodies could not be read: pieces go on %s as made",
             direction.wearer_name);
    return nullptr;
  }
  auto built = std::make_unique<BodyField>();
  FieldSettings settings;
  if (direction.made_for == kMale) {
    settings.loose = kLoose;
  }
  if (!built->build(from, skeleton.joints, to, settings)) {
    log_line("REFIT the bodies' difference could not be measured");
    return nullptr;
  }
  std::vector<std::uint8_t> from_head_bytes;
  std::vector<std::uint8_t> to_head_bytes;
  SkinFile from_head;
  SkinFile to_head;
  if (!read_game_file(direction.made_for_head, from_head_bytes) ||
      !read_game_file(direction.wearer_head, to_head_bytes) ||
      !read_skin(from_head_bytes, from_head) || !read_skin(to_head_bytes, to_head) ||
      !built->add_heads(from_head, to_head)) {
    log_line("REFIT the game's heads could not be measured: helmets go on %s as made",
             direction.wearer_name);
  }
  direction.wearer_joints = skeleton.joints;
  direction.body_field = std::move(built);
  log_line("REFIT body field of %zu points ready for %s", direction.body_field->size(),
           direction.wearer_name);
  return direction.body_field.get();
}

// Whether a path is a folder of its own, not a link to somewhere else.
bool plain_folder(const std::wstring& folder) {
  const DWORD attributes = GetFileAttributesW(folder.c_str());
  return attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_DIRECTORY) != 0 &&
         (attributes & FILE_ATTRIBUTE_REPARSE_POINT) == 0;
}

std::wstring made_refit_folder() {
  wchar_t temp[MAX_PATH];
  const DWORD length = GetTempPathW(MAX_PATH, temp);
  if (length == 0 || length >= MAX_PATH) {
    return {};
  }
  const std::wstring characters = std::wstring(temp) + L"kcds-characters";
  CreateDirectoryW(characters.c_str(), nullptr);
  const std::wstring folder = characters + L"\\refit";
  CreateDirectoryW(folder.c_str(), nullptr);
  if (!plain_folder(characters) || !plain_folder(folder)) {
    return {};
  }
  return folder;
}

// The folder the packs are kept in, made once; empty when there is none.
const std::wstring& refit_folder() {
  static const std::wstring folder = made_refit_folder();
  return folder;
}

std::uint64_t fnv1a(const std::string& text) {
  std::uint64_t hash = 1469598103934665603ULL;
  for (const char c : text) {
    hash = (hash ^ std::uint8_t(c)) * 1099511628211ULL;
  }
  return hash;
}

std::string utf8_of(const std::wstring& path) {
  const int size = WideCharToMultiByte(CP_UTF8, 0, path.c_str(), -1, nullptr, 0, nullptr, nullptr);
  if (size <= 1) {
    return {};
  }
  std::string text(std::size_t(size - 1), '\0');
  WideCharToMultiByte(CP_UTF8, 0, path.c_str(), -1, text.data(), size, nullptr, nullptr);
  return text;
}

// What the name of every pack of this fitting starts with.
std::wstring pack_prefix() {
  const std::string prefix = std::string("v") + kFitVersion + "_";
  return std::wstring(prefix.begin(), prefix.end());
}

// The pack kept for a fitted file; empty when there is no folder for it.
std::wstring pack_of(const std::string& fitted_path) {
  const std::wstring& folder = refit_folder();
  if (folder.empty()) {
    return {};
  }
  char name[32];
  std::snprintf(name, sizeof(name), "%016llx.pak",
                static_cast<unsigned long long>(fnv1a(fitted_path + "|" + kFitVersion)));
  return folder + L"\\" + pack_prefix() + std::wstring(name, name + std::strlen(name));
}

// Whether the pack of a fitted file is kept: a file of its own, not a folder or a link, that starts
// as a zip archive does. A pack cut short or replaced by something else is fitted and written anew.
bool kept(const std::string& fitted_path) {
  const std::wstring pack = pack_of(fitted_path);
  if (pack.empty()) {
    return false;
  }
  HANDLE file = CreateFileW(pack.c_str(), GENERIC_READ,
                            FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                            OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    return false;
  }
  constexpr std::array<std::uint8_t, 4> kEntry = {'P', 'K', 3, 4};
  constexpr std::array<std::uint8_t, 4> kEmpty = {'P', 'K', 5, 6};
  std::array<std::uint8_t, 4> start{};
  BY_HANDLE_FILE_INFORMATION info{};
  DWORD got = 0;
  const bool plain = GetFileInformationByHandle(file, &info) &&
                     (info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0 &&
                     (info.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) == 0 &&
                     (info.nFileSizeHigh != 0 || info.nFileSizeLow >= start.size());
  const bool read = plain && ReadFile(file, start.data(), DWORD(start.size()), &got, nullptr) &&
                    got == start.size();
  CloseHandle(file);
  return read && (start == kEntry || start == kEmpty);
}

// A part of a pack this old was left by a game that stopped while writing it (100 ns units).
constexpr std::uint64_t kStalePart = 60ULL * 60ULL * 10000000ULL;

std::uint64_t time_of(const FILETIME& time) {
  return (std::uint64_t(time.dwHighDateTime) << 32) | time.dwLowDateTime;
}

bool ends_with(const std::wstring& text, const std::wstring& end) {
  return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
}

// Removes the packs of an earlier fitting, which are never mounted again, and the parts of packs
// left unfinished. Those of this fitting stay, and so does anything that is not a file of its own.
void prune_refit_folder() {
  const std::wstring& folder = refit_folder();
  if (folder.empty()) {
    return;
  }
  WIN32_FIND_DATAW found{};
  HANDLE search = FindFirstFileW((folder + L"\\*").c_str(), &found);
  if (search == INVALID_HANDLE_VALUE) {
    return;
  }
  const std::wstring current = pack_prefix();
  FILETIME now{};
  GetSystemTimeAsFileTime(&now);
  std::size_t removed = 0;
  do {
    if ((found.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0 ||
        (found.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
      continue;
    }
    const std::wstring name = found.cFileName;
    const bool old_pack = ends_with(name, L".pak") && name.rfind(current, 0) != 0;
    const std::uint64_t written = time_of(found.ftLastWriteTime);
    const bool stale_part =
        ends_with(name, L".tmp") && time_of(now) > written && time_of(now) - written > kStalePart;
    if ((old_pack || stale_part) && DeleteFileW((folder + L"\\" + name).c_str())) {
      ++removed;
    }
  } while (FindNextFileW(search, &found));
  FindClose(search);
  if (removed > 0) {
    log_line("REFIT %zu packs of an earlier fitting or left unfinished removed", removed);
  }
}

// A path of the game's files under Objects/characters/ with forward slashes, or empty when it is
// none: a drive, a stream, a "." or ".." or an empty name on the way, or a control character would
// put a fitted file somewhere else in the game's files.
std::string characters_path(const std::string& path) {
  constexpr std::size_t kLongestPath = 512;
  std::string normal = path;
  std::replace(normal.begin(), normal.end(), '\\', '/');
  const std::string_view folder = kCharacters;
  if (normal.size() > kLongestPath || normal.compare(0, folder.size(), folder) != 0) {
    return {};
  }
  for (const char character : normal) {
    if (static_cast<unsigned char>(character) < 0x20 || character == ':') {
      return {};
    }
  }
  std::size_t start = folder.size();
  while (start <= normal.size()) {
    const std::size_t end = std::min(normal.find('/', start), normal.size());
    const std::string_view name = std::string_view(normal).substr(start, end - start);
    if (name.empty() || name == "." || name == "..") {
      return {};
    }
    start = end + 1;
  }
  return normal;
}

// The groups a dress hides are hidden on everything on the torso, and some of his pieces have
// vertices in them too.
std::vector<std::uint8_t> outside_dress_groups(std::vector<std::uint8_t> bytes) {
  std::vector<std::uint8_t> groups;
  if (!cut::read_hiding_groups(bytes, groups)) {
    return bytes;
  }
  for (std::uint8_t& one : groups) {
    one |= kDressGroupBits;
  }
  return cut::with_hiding_groups(bytes, groups);
}

// Writes the pack of a fitted file apart and moves it over the one kept, so that a pack is either
// whole or not there, also when several game clients start together.
bool write_pack(const std::string& fitted_path, std::vector<std::uint8_t> bytes) {
  const std::wstring pack = pack_of(fitted_path);
  if (pack.empty()) {
    return false;
  }
  const std::vector<std::uint8_t> zip =
      files::stored_zip_entries({{fitted_path, std::move(bytes)}});
  const std::wstring stem = pack + L"." + std::to_wstring(GetCurrentProcessId()) + L"." +
                            std::to_wstring(GetCurrentThreadId());
  std::wstring part;
  HANDLE file = INVALID_HANDLE_VALUE;
  constexpr int kMaxAttempts = 64;
  for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
    part = attempt == 0 ? stem + L".tmp" : stem + L"." + std::to_wstring(attempt) + L".tmp";
    file = CreateFileW(part.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                       FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
    if (file != INVALID_HANDLE_VALUE) {
      break;
    }
    if (GetLastError() != ERROR_FILE_EXISTS) {
      break;
    }
  }
  if (file == INVALID_HANDLE_VALUE) {
    return false;
  }
  bool written = true;
  std::size_t offset = 0;
  while (offset < zip.size()) {
    const std::size_t left = zip.size() - offset;
    const DWORD want = static_cast<DWORD>(std::min<std::size_t>(left, 1u << 24));
    DWORD put = 0;
    if (!WriteFile(file, zip.data() + offset, want, &put, nullptr) || put == 0) {
      written = false;
      break;
    }
    offset += put;
  }
  if (!CloseHandle(file)) {
    written = false;
  }
  if (written && MoveFileExW(part.c_str(), pack.c_str(), MOVEFILE_REPLACE_EXISTING)) {
    return true;
  }
  DeleteFileW(part.c_str());
  return written && kept(fitted_path);
}

// Fits the game's skin `original_path` as the file `fitted_path` and writes its pack, measuring its
// simulated mesh into `simulated`. A pack kept is not written again: pieces share their simulated
// meshes, and another piece may have mounted it already.
bool fit_file(Direction& direction, const std::string& original_path,
              const std::string& fitted_path, const FitOptions& options, bool over_her_body,
              SimulatedMesh& simulated) {
  const BodyField* body = field(direction);
  std::vector<std::uint8_t> bytes;
  if (!body || !read_game_file(original_path, bytes)) {
    return false;
  }
  std::vector<std::uint8_t> fitted_bytes =
      fit_piece(bytes, direction.wearer_joints, *body, options, simulated);
  if (fitted_bytes.empty()) {
    return false;
  }
  if (kept(fitted_path)) {
    return true;
  }
  if (over_her_body) {
    fitted_bytes = outside_dress_groups(std::move(fitted_bytes));
  }
  return write_pack(fitted_path, std::move(fitted_bytes));
}

bool mount_fitted(const std::string& fitted_path) {
  using OpenPacks = bool(__fastcall*)(void*, const char*, const char*, unsigned, void*);
  const std::string path = utf8_of(pack_of(fitted_path));
  return !path.empty() && slot<OpenPacks>(pak, kPakOpenPacks)(pak, binding_root.c_str(),
                                                              path.c_str(), kModPakFlags, nullptr);
}

bool body_part(std::uint32_t part) {
  for (const std::uint32_t wanted : kBodyParts) {
    if (part == wanted) {
      return true;
    }
  }
  return false;
}

// A text of a copied element made its own: the copy would otherwise free the original's.
void own_text(std::uint8_t* element, std::size_t offset, const std::string& text) {
  natives.string_init(element + offset);
  natives.string_assign(element + offset, text.c_str());
}

// The names an element's fitted files have; empty where it has none of that file.
struct FittedNames {
  std::string model;
  std::string simulation;
};

// A copy of an element (a skin, or a cloth) that draws the fitted files, held by a shared_ptr of
// its own (the two pointers in `shared`). Its strings are its own: nothing of the original is
// released.
bool copy_element(const std::uint8_t* original, bool cloth, const FittedNames& names,
                  void* shared[2]) {
  const std::size_t size = cloth ? kClothElementSize : kSkinElementSize;
  auto* element = static_cast<std::uint8_t*>(natives.allocate(size));
  auto* count = static_cast<std::uint8_t*>(natives.allocate(kCountSize));
  if (!element || !count) {
    return false;
  }
  std::memcpy(element, original, size);
  own_text(element, kModel, names.model);
  if (original[kMaterialSet]) {
    own_text(element, kMaterial, text_of(original, kMaterial));
  }
  if (cloth && original[kSimulationSet]) {
    own_text(element, kSimulation, names.simulation);
  }
  if (cloth && original[kBlendJointSet]) {
    own_text(element, kBlendJoint, text_of(original, kBlendJoint));
  }
  const void* vtable = cloth ? cloth_count_vtable : skin_count_vtable;
  std::memcpy(count, &vtable, sizeof(vtable));
  const std::int32_t one = 1;
  std::memcpy(count + 8, &one, sizeof(one));
  std::memcpy(count + 12, &one, sizeof(one));
  std::memcpy(count + 16, &element, sizeof(element));
  shared[0] = element;
  shared[1] = count;
  return true;
}

// A piece can wear one model twice, on its own and drawn over simulated cloth, and the two are
// fitted differently: each has a file of its own (named in shape/shape_layers.cpp too).
constexpr char kPlain[] = "";
constexpr char kCloth[] = "cloth_";
constexpr char kSimulated[] = "simulated_";

// The joints of a component that swing, each with its axis. The game has merged them already with
// those of the pieces it is derived from.
std::vector<Swing> swings_of(const void* component) {
  std::vector<Swing> swings;
  const auto* end = read<const std::uint8_t*>(component, kElementsEnd);
  const auto* at = read<const std::uint8_t*>(component, kElementsBegin);
  for (; joint_element_vtable && at && at < end; at += 16) {
    const auto* element = read<const std::uint8_t*>(at, 0);
    if (!element || read<const void*>(element, 0) != joint_element_vtable || !element[kJointSet]) {
      continue;
    }
    const auto* simulation = read<const void*>(element, kJointSimulation);
    if (!simulation) {
      continue;
    }
    const auto rotation = element[kRotationSet] ? read<std::array<float, 4>>(element, kRotation)
                                                : std::array<float, 4>{0.0f, 0.0f, 0.0f, 1.0f};
    if (const auto axis =
            turned_axis(read<std::array<float, 3>>(simulation, kSimulationAxis), rotation)) {
      swings.push_back({text_of(element, kJoint), *axis});
    }
  }
  return swings;
}

// What tells the fitted files of a model apart that two pieces wear with other axes.
std::string swings_name(const std::vector<Swing>& swings) {
  if (swings.empty()) {
    return {};
  }
  std::string text;
  for (const Swing& swing : swings) {
    char axis[64];
    std::snprintf(axis, sizeof(axis), " %.3f %.3f %.3f;", swing.axis[0], swing.axis[1],
                  swing.axis[2]);
    text += swing.joint + axis;
  }
  char name[24];
  std::snprintf(name, sizeof(name), "swings_%08x_", static_cast<unsigned>(fnv1a(text)));
  return name;
}

// The name of the file of `model` fitted for a use, beside it.
std::string fitted_name(const Direction& direction, const std::string& use,
                        const std::string& model) {
  const std::size_t slash = model.find_last_of("/\\");
  const std::size_t name = slash == std::string::npos ? 0 : slash + 1;
  return model.substr(0, name) + direction.prefix + use + model.substr(name);
}

// Her body is one element on the torso, hands and feet with it, and a man's piece there takes its
// place unless it says otherwise.
bool keeps_her_body(const Direction& direction, std::uint32_t part) {
  return natives.name_hiding_groups && direction.made_for == kMale && part == kTorso;
}

// The game keeps the quilted coats that go under armour in a folder of their own.
bool is_under_armour(const std::string& path) {
  constexpr std::string_view kFolder = "/gambeson/";
  return std::search(path.begin(), path.end(), kFolder.begin(), kFolder.end(),
                     [](char have, char want) {
                       const char letter = have == '\\' ? '/' : have;
                       return std::tolower(static_cast<unsigned char>(letter)) == want;
                     }) != path.end();
}

// Whether a part is worn on the head alone. Without the game's heads it stays as it was made.
bool on_head(std::uint32_t part) {
  return part == kHead || part == kFace;
}

// The fitted files of an element provided, as mounted packs, written first when they are not kept
// from an earlier start. False when it stays as it is: another kind, another part, or a file of it
// that could not be fitted.
bool fit_element(Direction& direction, const std::string& file_path, const std::uint8_t* element,
                 bool cloth, const std::vector<Swing>& swings, FittedNames& names) {
  const std::string model = element[kModelSet] ? text_of(element, kModel) : "";
  const auto part = read<std::uint32_t>(element, kPart);
  if (model.empty() || !body_part(part) || !pak || binding_root.empty() || refit_folder().empty()) {
    return false;
  }
  if (on_head(part)) {
    const BodyField* body = field(direction);
    if (!body || !body->has_heads()) {
      return false;
    }
  }
  const std::string folder = kCharacters + file_path;
  const std::string simulation =
      cloth && element[kSimulationSet] ? text_of(element, kSimulation) : "";
  FitOptions options;
  options.for_woman = direction.made_for == kMale;
  if (part == kNeck || on_head(part)) {
    options.worn = Worn::Hood;
  } else if (part == kFeet) {
    options.worn = Worn::Shoe;
  } else if (part == kHands) {
    options.worn = Worn::Glove;
  } else {
    options.worn = part == kLegs ? Worn::Hose : Worn::Clothes;
    options.swings = swings;
  }
  names.model = fitted_name(
      direction, (simulation.empty() ? kPlain : kCloth) + swings_name(options.swings), model);
  // The files read and written are the game's own under Objects/characters/, and nowhere else.
  const std::string original = characters_path(folder + model);
  const std::string drawn = characters_path(folder + names.model);
  std::string original_simulation;
  std::string moved;
  if (!simulation.empty()) {
    names.simulation = fitted_name(direction, kSimulated, simulation);
    original_simulation = characters_path(folder + simulation);
    moved = characters_path(folder + names.simulation);
  }
  if (original.empty() || drawn.empty() ||
      (!simulation.empty() && (original_simulation.empty() || moved.empty()))) {
    log_line("REFIT %s%s is no file of the game's characters (kept as made)", folder.c_str(),
             model.c_str());
    return false;
  }
  // The two meshes of a cloth are made together: the joints of the drawn one follow the other. The
  // simulated one is measured again when only the drawn one has to be written.
  const bool drawn_kept = kept(drawn);
  bool done = drawn_kept && (moved.empty() || kept(moved));
  if (!done) {
    SimulatedMesh simulated;
    if (direction.made_for == kMale) {
      options.skirt_room = part == kWaist || part == kTorso ? kSkirtRoom : 0.0f;
      options.under_armour = is_under_armour(original);
      options.hanging_room = kBeltRoom;
    }
    options.is_simulated = true;
    done =
        moved.empty() || fit_file(direction, original_simulation, moved, options, false, simulated);
    options.is_simulated = false;
    done = done && (drawn_kept || fit_file(direction, original, drawn, options,
                                           keeps_her_body(direction, part), simulated));
  }
  if (!done || (!moved.empty() && !mount_fitted(moved)) || !mount_fitted(drawn)) {
    log_line("REFIT %s%s not fitted (kept as made)", folder.c_str(), model.c_str());
    return false;
  }
  log_line("REFIT %s%s fitted to %s%s", folder.c_str(), model.c_str(), direction.wearer_name,
           moved.empty() ? "" : " with its simulated mesh");
  return true;
}

// The names of the groups in a subtree of a component's set, a space after each.
std::string group_names(const void* node) {
  if (!node || read<std::uint8_t>(node, kNodeIsHead) != 0) {
    return {};
  }
  const auto* group = read<const void*>(node, kNodeValue);
  const std::string name = group ? std::string(text_of(group, kGroupName)) + " " : "";
  return group_names(read<const void*>(node, kNodeLeft)) + name +
         group_names(read<const void*>(node, kNodeRight));
}

// Hides the named groups with the component's own.
void hide_too(void* component, const char* groups) {
  if (!natives.name_hiding_groups) {
    return;
  }
  const auto* head = read<const void*>(component, kHidingGroups);
  if (!head) {
    return;
  }
  const std::string names = group_names(read<const void*>(head, kNodeParent)) + groups;
  struct {
    const char* characters;
    std::size_t length;
  } text{names.c_str(), names.size()};
  natives.name_hiding_groups(static_cast<std::uint8_t*>(component) + kHidingGroups, &text);
  log_line("REFIT %s hides: %s", text_of(component, kFilePath), names.c_str());
}

// The fitted copy of `component`; an empty one when nothing of it is refitted.
Fitted make_fitted(Direction& direction, void* component) {
  Fitted result;
  const std::string file_path = text_of(component, kFilePath);
  struct Swap {
    std::size_t index;
    void* shared[2];
  };
  std::vector<Swap> swaps;
  const std::vector<Swing> swings = swings_of(component);
  bool skirt = false;
  bool over_body = false;
  auto* begin = read<std::uint8_t*>(component, kElementsBegin);
  auto* end = read<std::uint8_t*>(component, kElementsEnd);
  std::size_t index = 0;
  for (auto* at = begin; at && at < end; at += 16, ++index) {
    auto* element = read<std::uint8_t*>(at, 0);
    if (!element) {
      continue;
    }
    const auto* vtable = read<const void*>(element, 0);
    const bool cloth = cloth_element_vtable && cloth_count_vtable && vtable == cloth_element_vtable;
    if (vtable != skin_element_vtable && !cloth) {
      continue;
    }
    const auto part = read<std::uint32_t>(element, kPart);
    const bool keeps_body = element[kModelSet] && keeps_her_body(direction, part);
    FittedNames names;
    if (!fit_element(direction, file_path, element, cloth, swings, names)) {
      if (!keeps_body) {
        continue;
      }
      // It is copied all the same, so that she keeps her body under it.
      names = {text_of(element, kModel),
               cloth && element[kSimulationSet] ? text_of(element, kSimulation) : ""};
    }
    Swap swap{index, {nullptr, nullptr}};
    if (!copy_element(element, cloth, names, swap.shared)) {
      continue;
    }
    if (keeps_body) {
      static_cast<std::uint8_t*>(swap.shared[0])[kKeepBodyLayer] = 1;
      over_body = true;
    }
    if (cloth && direction.made_for == kMale && (part == kWaist || part == kTorso)) {
      std::memcpy(static_cast<std::uint8_t*>(swap.shared[0]) + kMostRise, &kRise, sizeof(kRise));
    }
    swaps.push_back(swap);
    skirt = skirt || part == kWaist;
  }
  if (swaps.empty()) {
    return result;
  }
  using Clone = void*(__fastcall*)(void*, void**);
  void* clone[2] = {nullptr, nullptr};
  slot<Clone>(component, kCloneSlot * sizeof(void*))(component, clone);
  if (!clone[0]) {
    return result;
  }
  auto* clone_begin = read<std::uint8_t*>(clone[0], kElementsBegin);
  auto* clone_end = read<std::uint8_t*>(clone[0], kElementsEnd);
  if (clone_begin == nullptr || clone_end == nullptr || clone_end < clone_begin) {
    log_line("REFIT %s has a copy without elements (kept as made)", file_path.c_str());
    return result;
  }
  const std::size_t clone_count = static_cast<std::size_t>(clone_end - clone_begin) / 16;
  for (const Swap& swap : swaps) {
    if (swap.index >= clone_count) {
      continue;
    }
    std::uint8_t* entry = clone_begin + swap.index * 16;
    // The copy's entry held the original element; that reference is left to the original.
    std::memcpy(entry, swap.shared, sizeof(swap.shared));
  }
  if (skirt && direction.made_for == kFemale) {
    hide_too(clone[0], kHoseWaist);
  }
  if (over_body) {
    hide_too(clone[0], kDressGroups);
  }
  result.shared[0] = clone[0];
  result.shared[1] = clone[1];
  copies.insert(clone[0]);
  return result;
}

}  // namespace

bool install(const Natives& given, Logger logger) {
  installed = false;
  natives = given;
  log_line = logger ? logger : quiet;
  if (!natives.image || !natives.allocate || !natives.string_init || !natives.string_assign) {
    return false;
  }
  clothing_vtable = vtable_of(kClothingType);
  skin_element_vtable = vtable_of(kSkinElementType);
  skin_count_vtable = vtable_of(kSkinCountType);
  cloth_element_vtable = vtable_of(kClothElementType);
  cloth_count_vtable = vtable_of(kClothCountType);
  if (!cloth_element_vtable || !cloth_count_vtable) {
    log_line("REFIT the cloth element was not found: cloth stays as made");
  }
  joint_element_vtable = vtable_of(kJointElementType);
  if (!joint_element_vtable) {
    log_line("REFIT the joint element was not found: pouches can swing into a woman's skirt");
  }
  if (!undrawn::install(vtable_of(kBodyType), natives.merge_features, logger)) {
    log_line("REFIT the undrawn parts were not found: some of a man's piece show on a woman");
  }
  installed = clothing_vtable && skin_element_vtable && skin_count_vtable;
  if (installed) {
    prune_refit_folder();
  }
  return installed;
}

void set_pak(void* game_pak, const char* root) {
  pak = game_pak;
  binding_root = root ? root : "";
}

void* const* fitted_for(std::uint8_t wearer, void* const* component) {
  if (!installed || !pak || !component || !component[0]) {
    return nullptr;
  }
  Direction& direction = wearer == kFemale ? for_women : for_men;
  void* object = component[0];
  const auto* bytes = static_cast<const std::uint8_t*>(object);
  if (read<const void*>(object, 0) != clothing_vtable || copies.count(object) != 0 ||
      !bytes[kGenderSet] || bytes[kGender] != direction.made_for) {
    return nullptr;
  }
  auto found = direction.fitted.find(object);
  if (found == direction.fitted.end()) {
    found = direction.fitted.emplace(object, make_fitted(direction, object)).first;
  }
  return found->second.shared[0] ? found->second.shared : nullptr;
}

}  // namespace kcds::runtime::appearance::refit::pieces
