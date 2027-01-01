#include "../store_copy.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "kcd2s/testkit.hpp"

namespace fs = std::filesystem;
namespace launch = kcds::runtime::launch;

namespace {

fs::path fresh_root(const char* name) {
  const fs::path root = fs::temp_directory_path() / "kcds-store-copy-test" / name;
  std::error_code ec;
  fs::remove_all(root, ec);
  fs::create_directories(root / "Bin" / "Build");
  return root;
}

std::string json_path(const fs::path& path) {
  const auto utf8 = path.generic_u8string();
  return {utf8.begin(), utf8.end()};
}

void write(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  std::ofstream(path, std::ios::binary) << text;
}

}  // namespace

KCD2S_TEST(store_copy, epic_ids_from_a_mancpn_and_a_launcher_manifest) {
  const auto mancpn = launch::parse_epic_ids(
      "{\n\t\"FormatVersion\": 0,\n\t\"AppName\": \"AppOne\",\n"
      "\t\"CatalogItemId\": \"item1\",\n\t\"CatalogNamespace\": \"ns1\"\n}");
  KCD2S_CHECK(mancpn.has_value());
  KCD2S_CHECK_EQ(mancpn->app_name, std::string("AppOne"));
  KCD2S_CHECK_EQ(mancpn->catalog_item, std::string("item1"));
  KCD2S_CHECK_EQ(mancpn->catalog_namespace, std::string("ns1"));

  const std::string item =
      "{\"FormatVersion\":0,\"bIsIncompleteInstall\":false,\"DisplayName\":\"Game\","
      "\"InstallLocation\":\"D:\\\\Epic Games\\\\Game\",\"LaunchExecutable\":"
      "\"Bin/Build/KingdomCome.exe\",\"CatalogNamespace\":\"ns2\",\"CatalogItemId\":\"item2\","
      "\"AppName\":\"AppTwo\"}";
  const auto ids = launch::parse_epic_ids(item);
  KCD2S_CHECK(ids.has_value());
  KCD2S_CHECK_EQ(ids->app_name, std::string("AppTwo"));
  KCD2S_CHECK_EQ(launch::epic_install_location(item), std::string("D:\\Epic Games\\Game"));
}

KCD2S_TEST(store_copy, epic_ids_need_all_three_values) {
  KCD2S_CHECK(!launch::parse_epic_ids("").has_value());
  KCD2S_CHECK(!launch::parse_epic_ids("{\"AppName\":\"A\",\"CatalogItemId\":\"I\"}").has_value());
  KCD2S_CHECK(!launch::parse_epic_ids(
                   "{\"AppName\":\"\",\"CatalogItemId\":\"I\",\"CatalogNamespace\":\"N\"}")
                   .has_value());
  // A key that is only a value elsewhere is not the key.
  KCD2S_CHECK(!launch::parse_epic_ids(
                   "{\"Note\":\"AppName\",\"CatalogItemId\":\"I\",\"CatalogNamespace\":\"N\"}")
                   .has_value());
}

KCD2S_TEST(store_copy, epic_uri_names_namespace_item_and_app) {
  const launch::EpicIds ids{"App Name", "ns", "item"};
  KCD2S_CHECK_EQ(launch::epic_launch_uri(ids),
                 std::string("com.epicgames.launcher://apps/ns%3Aitem%3AApp%20Name?action=launch&"
                             "silent=true"));
}

KCD2S_TEST(store_copy, manifests_require_bounded_well_formed_json) {
  const std::string fields = R"("CatalogNamespace":"n","CatalogItemId":"i","AppName":"a")";
  KCD2S_CHECK(!launch::parse_epic_ids(R"({"nested":[{)" + fields + "}]}"));
  KCD2S_CHECK(!launch::parse_epic_ids("{" + fields + "} trailing"));
  KCD2S_CHECK(!launch::parse_epic_ids("{" + fields + ",\"extra\":\"\\uD800\"}"));
  KCD2S_CHECK(!launch::parse_epic_ids("{" + fields + ",\"extra\":\"\\uDC00\"}"));
  KCD2S_CHECK(!launch::parse_epic_ids("{" + fields + R"(,"extra":)" + std::string(40, '[') + "0" +
                                      std::string(40, ']') + "}"));
  KCD2S_CHECK(!launch::parse_epic_ids("{" + fields + "}" + std::string(1024 * 1024, ' ')));
}

KCD2S_TEST(store_copy, eosh_prefers_installed_for_the_same_directory) {
  const auto root = fresh_root("eosh");
  fs::create_directories(root / ".egstore");
  const auto data = root / "ProgramData";
  const auto folder = data / "Epic/EpicOnlineServicesShared/InstallHelper/InstalledItems";
  const auto location = json_path(root);
  write(folder / "a.egi", R"({"v4":{"state":"Updating","dir":")" + location +
                              R"(","sandboxId":"s","itemId":"i","artifactId":"fallback"}})");
  write(folder / "b.egi", R"({"v4":{"state":"Installed","dir":")" + json_path(root / "Bin") +
                              R"(","sandboxId":"s","itemId":"i","artifactId":"other"}})");
  auto ids = launch::find_epic_ids(root, data, {});
  KCD2S_CHECK(ids && ids->app_name == "fallback");
  write(folder / "c.egi", R"({"v4":{"state":"Installed","dir":")" + location +
                              R"(","manifestData":{"launchExe":"Bin/Build/KingdomCome.exe",)"
                              R"("artifactId":"nested"},"sandboxId":"sandbox","itemId":"item",)"
                              R"("artifactId":"installed"}})");
  ids = launch::find_epic_ids(root, data, {});
  KCD2S_CHECK(ids && ids->catalog_namespace == "sandbox" && ids->catalog_item == "item" &&
              ids->app_name == "installed");
}

KCD2S_TEST(store_copy, epic_build_and_sdk_are_independent_store_markers) {
  const auto root = fresh_root("egs-build");
  const auto exe = root / "Bin/Win64MasterMasterEgsPGO/KingdomCome.exe";
  write(exe, "");
  const auto mixed = root / "Bin/win64MASTERMastErEgsPgo/KingdomCome.exe";
  KCD2S_CHECK(launch::store_of_install(root, mixed, std::nullopt) == launch::Store::Epic);
  write(exe.parent_path() / "EOSSDK-Win64-Shipping.dll", "");
  KCD2S_CHECK(launch::store_of_install(root, exe) == launch::Store::Epic);

  const auto generic = root / "Bin/Build/KingdomCome.exe";
  write(generic, "");
  write(generic.parent_path() / "EOSSDK-Win64-Shipping.dll", "");
  KCD2S_CHECK(launch::store_of_install(root, generic) == launch::Store::Epic);
  write(generic.parent_path() / "steam_api64.dll", "");
  KCD2S_CHECK(launch::store_of_install(root, generic, std::nullopt) == launch::Store::Steam);
  const auto gog = fresh_root("gog-sdk");
  write(gog / "goggame-1.info", "{}");
  write(gog / "Bin/Build/EOSSDK-Win64-Shipping.dll", "");
  KCD2S_CHECK(launch::store_of_install(gog, gog / "Bin/Build/KingdomCome.exe", std::nullopt) ==
              launch::Store::Gog);
  write(root / "MicrosoftGame.config", "");
  KCD2S_CHECK(launch::store_of_install(root, exe) == launch::Store::MsStore);
}

KCD2S_TEST(store_copy, eglv2_replays_updates_moves_and_deletions_by_id) {
  const auto root = fresh_root("eglv2");
  const auto local = root / "LocalAppData";
  const auto file = local / "com.epicgames.eglv2/installations.jsonl";
  const auto location = json_path(root);
  const std::string pending = R"({"version":1})"
                              "\r\n"
                              R"({"installationId":"game","complete":false,"dir":")" +
                              location +
                              R"(","namespace":"s","itemId":"i","artifactId":"pending"})"
                              "\n";
  write(file, pending);
  KCD2S_CHECK(!launch::find_epic_ids(root, {}, local));
  const auto journal = pending + R"({"installationId":"z","dir":")" + location +
                       R"(","namespace":"s","itemId":"i","artifactId":"older"})"
                       "\n"
                       R"({"installationId":"game","complete":true,"path":")" +
                       location +
                       R"(","sandboxId":"sandbox","itemId":"item","appName":"current"})"
                       "\r\n"
                       R"({"installationId":"gone","dir":")" +
                       location +
                       R"(","namespace":"s","itemId":"i","artifactId":"deleted"})"
                       "\n"
                       R"({"installationId":"gone","deleted":true})"
                       "\n";
  write(file, journal + R"({"installationId":)");
  auto ids = launch::find_epic_ids(root, {}, local);
  KCD2S_CHECK(ids && ids->app_name == "current" && ids->catalog_namespace == "sandbox" &&
              ids->catalog_item == "item");
  KCD2S_CHECK(launch::store_of_install(root, root / "Bin/Build/KingdomCome.exe", ids) ==
              launch::Store::Epic);
  const auto moved = journal + R"({"installationId":"game","dir":")" + json_path(root / "Bin") +
                     R"(","namespace":"s","itemId":"i","artifactId":"moved"})"
                     "\n";
  write(file, moved);
  ids = launch::find_epic_ids(root, {}, local);
  KCD2S_CHECK(ids && ids->app_name == "older");
  write(file, moved + R"({"installationId":"z","deleted":true})");
  KCD2S_CHECK(!launch::find_epic_ids(root, {}, local));
}

KCD2S_TEST(store_copy, epic_sources_have_stable_priority) {
  const auto root = fresh_root("priority");
  const auto data = root / "ProgramData";
  const auto custom = root / "custom";
  const auto location = json_path(root);
  const auto lookup = [&]() {
    const auto ids = launch::find_epic_ids(root, data, {}, custom);
    return ids ? ids->app_name : std::string();
  };
  write(data / "Epic/UnrealEngineLauncher/LauncherInstalled.dat",
        R"({"InstallationList":[{"InstallLocation":")" + json_path(root / "Bin") +
            R"(","NamespaceId":"ns","ItemId":"it","AppName":"wrong"},)"
            R"({"InstallLocation":")" +
            location + R"(","NamespaceId":"ns","ItemId":"it","ArtifactId":"list"}]})");
  const auto ids = launch::find_epic_ids(root, data);
  KCD2S_CHECK(ids && ids->app_name == "list" && ids->catalog_namespace == "ns" &&
              ids->catalog_item == "it");
  write(custom / "installations.jsonl",
        R"({"installationId":"a","dir":")" + location +
            R"(","namespace":"n","itemId":"i","artifactId":"journal"})");
  KCD2S_CHECK_EQ(lookup(), std::string("journal"));
  write(data / "Epic/EpicOnlineServicesShared/InstallHelper/InstalledItems/game.egi",
        R"({"v4":{"state":"Installed","dir":")" + location +
            R"(","sandboxId":"n","itemId":"i","artifactId":"eosh"}})");
  KCD2S_CHECK_EQ(lookup(), std::string("eosh"));
  write(data / "Epic/EpicGamesLauncher/Data/Manifests/game.item",
        R"({"InstallLocation":")" + location +
            R"(","CatalogNamespace":"n","CatalogItemId":"i","AppName":"legacy"})");
  KCD2S_CHECK_EQ(lookup(), std::string("legacy"));
  write(root / ".egstore/game.mancpn",
        R"({"CatalogNamespace":"n","CatalogItemId":"i","AppName":"local"})");
  KCD2S_CHECK_EQ(lookup(), std::string("local"));
}

KCD2S_TEST(store_copy, escaped_unicode_directory_and_surrogate_pair_match) {
  const auto base = fresh_root("unicode");
  const auto root = base / u8"Kon\u011b \U0001F40E";
  fs::create_directories(root);
  const auto data = base / "ProgramData";
  write(
      data / "Epic/EpicGamesLauncher/Data/Manifests/unicode.item",
      "\xEF\xBB\xBF"
      R"({"InstallLocation":")" +
          json_path(base) +
          R"(/Kon\u011b \ud83d\udc0e","CatalogNamespace":"n","CatalogItemId":"i","AppName":"\u0041"})");
  const auto ids = launch::find_epic_ids(root, data);
  KCD2S_CHECK(ids && ids->app_name == "A");
}

KCD2S_TEST(store_copy, store_is_read_from_the_install_root) {
  const fs::path steam = fresh_root("steam");
  KCD2S_CHECK(launch::store_of_install(steam, {}, std::nullopt) == launch::Store::Steam);

  const fs::path epic = fresh_root("epic");
  write(epic / ".egstore" / "0123.mancpn",
        "{\"AppName\":\"A\",\"CatalogItemId\":\"I\",\"CatalogNamespace\":\"N\"}");
  KCD2S_CHECK(launch::store_of_install(epic) == launch::Store::Epic);
  const auto ids = launch::find_epic_ids(epic, fs::path());
  KCD2S_CHECK(ids.has_value());
  KCD2S_CHECK_EQ(ids->catalog_namespace, std::string("N"));

  // An install without .egstore ids, recorded by the Epic launcher's manifest.
  const fs::path recorded = fresh_root("epic-recorded");
  fs::create_directories(recorded / ".egstore");
  const fs::path program_data = recorded.parent_path() / "ProgramData";
  const auto escaped = json_path(recorded);
  write(program_data / "Epic" / "EpicGamesLauncher" / "Data" / "Manifests" / "A.item",
        "{\"InstallLocation\":\"" + escaped +
            "\",\"AppName\":\"Rec\",\"CatalogItemId\":\"RI\",\"CatalogNamespace\":\"RN\"}");
  write(program_data / "Epic" / "EpicGamesLauncher" / "Data" / "Manifests" / "B.item",
        "{\"InstallLocation\":\"" + json_path(recorded / "Bin") +
            "\",\"AppName\":\"Other\",\"CatalogItemId\":\"OI\","
            "\"CatalogNamespace\":\"ON\"}");
  const auto recorded_ids = launch::find_epic_ids(recorded, program_data);
  KCD2S_CHECK(recorded_ids.has_value());
  KCD2S_CHECK_EQ(recorded_ids->app_name, std::string("Rec"));
  KCD2S_CHECK(!launch::find_epic_ids(fresh_root("no-ids"), program_data).has_value());

  const fs::path gog = fresh_root("gog");
  write(gog / "goggame-1234567890.info", "{}");
  KCD2S_CHECK(launch::store_of_install(gog, {}, std::nullopt) == launch::Store::Gog);

  const fs::path store = fresh_root("msstore");
  write(store / "appxmanifest.xml", "<Package/>");
  write(store / ".egstore" / "x.mancpn", "{}");
  // A package manifest wins: such a copy is never started as a plain process.
  KCD2S_CHECK(launch::store_of_install(store) == launch::Store::MsStore);

  std::error_code ec;
  fs::remove_all(fs::temp_directory_path() / "kcds-store-copy-test", ec);
}
