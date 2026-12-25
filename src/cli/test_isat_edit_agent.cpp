#include <nlohmann/json.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifndef _WIN32
#include <sys/wait.h>
#endif

namespace fs = std::filesystem;
using json = nlohmann::json;

static int g_fails = 0;

static void expect(bool cond, const std::string& msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    ++g_fails;
  }
}

struct CmdResult {
  int code = -1;
  std::string out;
  std::string err;
};

static std::string shell_quote(const std::string& s) {
#ifdef _WIN32
  std::string out = "\"";
  for (char c : s) {
    if (c == '"')
      out += "\\\"";
    else
      out += c;
  }
  out += "\"";
  return out;
#else
  std::string out = "'";
  for (char c : s) {
    if (c == '\'')
      out += "'\\''";
    else
      out += c;
  }
  out += "'";
  return out;
#endif
}

static int decode_status(int status) {
#ifdef _WIN32
  return status;
#else
  if (WIFEXITED(status))
    return WEXITSTATUS(status);
  return 1;
#endif
}

static std::string read_file(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::string cleaned;
  cleaned.reserve(text.size());
  for (char c : text) {
    if (c != '\r')
      cleaned.push_back(c);
  }
  return cleaned;
}

static CmdResult run_cmd(const std::vector<std::string>& args) {
  CmdResult r;
  std::ostringstream cmd;
  for (size_t i = 0; i < args.size(); ++i) {
    if (i)
      cmd << ' ';
    cmd << shell_quote(args[i]);
  }
  const fs::path out_path = fs::temp_directory_path() / "isat_edit_agent_stdout.txt";
  const fs::path err_path = fs::temp_directory_path() / "isat_edit_agent_stderr.txt";
#ifdef _WIN32
  const std::string full = "cmd /c \"" + cmd.str() + " >" + shell_quote(out_path.string()) + " 2>" +
                           shell_quote(err_path.string()) + "\"";
#else
  const std::string full =
      cmd.str() + " >" + shell_quote(out_path.string()) + " 2>" + shell_quote(err_path.string());
#endif
  r.code = decode_status(std::system(full.c_str()));
  r.out = read_file(out_path);
  r.err = read_file(err_path);
  return r;
}

static json last_event(const std::string& stdout_text, std::string* error) {
  json last;
  std::istringstream in(stdout_text);
  std::string line;
  bool found = false;
  while (std::getline(in, line)) {
    if (line.rfind("ISAT_EVENT ", 0) != 0)
      continue;
    try {
      last = json::parse(line.substr(11));
      found = true;
    } catch (const std::exception& e) {
      if (error)
        *error = e.what();
      return json();
    }
  }
  if (!found && error)
    *error = "no ISAT_EVENT line";
  return last;
}

static void write_text(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path);
  out << text;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: test_isat_edit_agent <isat> <isat_edit>\n";
    return 2;
  }
  const std::string isat = argv[1];
  const std::string isat_edit = argv[2];

  CmdResult help = run_cmd({isat_edit, "--help"});
  expect(help.code == 0, "isat_edit --help exits 0");
  expect(help.out.find("image_id, u, v") != std::string::npos, "help mentions image pixels");
  expect(help.out.rfind("ISAT_EVENT ", 0) != 0, "help is human text");

  CmdResult catalog = run_cmd({isat, "catalog"});
  expect(catalog.code == 0, "catalog exits 0");
  std::string parse_error;
  json catalog_event = last_event(catalog.out, &parse_error);
  expect(catalog_event.value("type", "") == "catalog" && catalog_event.value("ok", false),
         "catalog event");
  bool has_edit = false;
  bool has_inspect_edit = false;
  for (const auto& tool : catalog_event["data"]["tools"]) {
    if (tool.value("name", "") == "isat_edit")
      has_edit = true;
  }
  for (const auto& ev : catalog_event["data"]["tools"][0]["events"]) {
    if (ev == "inspect.edit")
      has_inspect_edit = true;
  }
  expect(has_edit, "catalog lists isat_edit");
  expect(has_inspect_edit, "catalog lists inspect.edit");

  CmdResult describe = run_cmd({isat, "describe", "isat_edit"});
  json describe_event = last_event(describe.out, &parse_error);
  expect(describe.code == 0 && describe_event.value("ok", false), "describe isat_edit");
  expect(describe_event["data"].value("name", "") == "isat_edit", "describe name");

  CmdResult usage = run_cmd({isat_edit, "observe", "--sparse", "missing"});
  expect(usage.code == 2, "observe missing args is usage error");
  json usage_event = last_event(usage.out, &parse_error);
  expect(usage_event.value("ok", true) == false && usage_event.value("code", "") == "usage_error",
         "usage_error code");

  const fs::path root = fs::temp_directory_path() / "isat_edit_agent_fixture";
  fs::remove_all(root);
  const fs::path sparse = root / "sparse";
  fs::create_directories(sparse);
  write_text(sparse / "cameras.txt", "1 PINHOLE 100 80 50 50 50 40\n");
  write_text(sparse / "images.txt", "1 1 0 0 0 0 0 0 1 a.jpg\n"
                                    "50 40 -1\n");
  write_text(sparse / "points3D.txt", "1 0 0 1 1 2 3 0.1 1 0\n");
  const fs::path project = root / "scene.iat_view.json";
  json project_json = {{"format", "isat_viewer_project_v1"},
                       {"sparse_dir", sparse.string()},
                       {"aligned", false},
                       {"control_points", json::array()}};
  write_text(project, project_json.dump(2) + "\n");

  CmdResult add =
      run_cmd({isat_edit, "add-gcp", "--sparse", sparse.string(), "--project", project.string(),
               "--name", "GCP_A", "--x", "1", "--y", "2", "--z", "3"});
  json add_event = last_event(add.out, &parse_error);
  expect(add.code == 0 && add_event.value("ok", false), "add-gcp succeeds");
  expect(add_event["data"].value("gcp_id", 0) == 1, "add-gcp id");

  CmdResult observe =
      run_cmd({isat_edit, "observe", "--sparse", sparse.string(), "--project", project.string(),
               "--gcp-id", "1", "--image-id", "1", "--u", "50.5", "--v", "40.25"});
  json observe_event = last_event(observe.out, &parse_error);
  expect(observe.code == 0 && observe_event.value("ok", false), "observe succeeds");
  expect(observe_event["data"]["observation"].value("image_id", 0) == 1, "observe image_id");
  expect(observe_event["data"]["observation"].value("u", 0.0) == 50.5, "observe u");

  json saved;
  {
    std::ifstream in(project);
    in >> saved;
  }
  expect(!saved.contains("last_observation") && !saved.contains("last_gcp_id"),
         "runtime fields stay out of the project");
  expect(saved["control_points"][0]["observations"][0].value("image_id", 0) == 1,
         "saved observation uses image_id");

  CmdResult update =
      run_cmd({isat_edit, "update-gcp", "--sparse", sparse.string(), "--project", project.string(),
               "--gcp-id", "1", "--name", "GCP_B", "--sx", "0.02", "--sy", "0.03", "--sz", "0.04"});
  json update_event = last_event(update.out, &parse_error);
  expect(update.code == 0 && update_event.value("ok", false), "update-gcp succeeds");

  {
    json saved_project;
    std::ifstream in(project);
    in >> saved_project;
    saved_project["control_points"][0]["xyz_recon"] = {0.0, 0.0, 1.0};
    saved_project["ba_rmse_px"] = 0.12;
    std::ofstream out(project);
    out << saved_project.dump(2);
  }

  CmdResult inspect = run_cmd({isat, "inspect-edit", "--project", project.string()});
  json inspect_event = last_event(inspect.out, &parse_error);
  expect(inspect.code == 0 && inspect_event.value("type", "") == "inspect.edit", "inspect-edit");
  expect(inspect_event["data"].value("control_point_count", 0) == 1, "inspect control points");
  expect(inspect_event["data"]["control_points"][0]["observations"][0].value("v", 0.0) == 40.25,
         "inspect observation v");
  expect(inspect_event["data"]["control_points"][0].value("name", "") == "GCP_B", "updated name");
  expect(inspect_event["data"]["control_points"][0]["sigma"][0].get<double>() == 0.02,
         "updated sigma");
  expect(inspect_event["data"]["images"][0].value("image_id", 0) == 1, "image id mapping");
  expect(inspect_event["data"]["images"][0].value("name", "") == "a.jpg", "image name mapping");
  expect(inspect_event["data"].value("ba_rmse_px", 0.0) == 0.12, "ba rmse");
  expect(inspect_event["data"]["control_points"][0]["observations"][0].contains("residual_px"),
         "observation residual");

  const fs::path csv = root / "gcps.csv";
  write_text(csv, "name,x,y,z,sx,sy,sz,type\n"
                  "CSV_1,4,5,6,0.1,0.1,0.2,check\n");
  CmdResult imported_csv = run_cmd({isat_edit, "import-csv", "--sparse", sparse.string(),
                                    "--project", project.string(), "--csv", csv.string()});
  json csv_event = last_event(imported_csv.out, &parse_error);
  expect(imported_csv.code == 0 && csv_event["data"].value("imported", 0) == 1, "import-csv");

  const fs::path iat = root / "project.iat";
  write_text(iat,
             "{\n"
             "  \"project\": {\n"
             "    \"gcp_database\": [\n"
             "      {\"key\": 7, \"value\": {\n"
             "        \"gcp_id\": 7, \"gcp_name\": \"IAT_1\",\n"
             "        \"x\": 7, \"y\": 8, \"z\": 9,\n"
             "        \"cov_xx\": 0.04, \"cov_yy\": 0.04, \"cov_zz\": 0.09,\n"
             "        \"observations\": [{\"image_id\": 1, \"pixel_x\": 51.0, \"pixel_y\": 41.0}]\n"
             "      }}\n"
             "    ]\n"
             "  }\n"
             "}\n");
  CmdResult imported_iat = run_cmd({isat_edit, "import-project", "--sparse", sparse.string(),
                                    "--project", project.string(), "--from-project", iat.string()});
  json iat_event = last_event(imported_iat.out, &parse_error);
  expect(imported_iat.code == 0 && iat_event["data"].value("imported", 0) == 1, "import-project");

  CmdResult after_import = run_cmd({isat, "inspect-edit", "--project", project.string()});
  json after_event = last_event(after_import.out, &parse_error);
  expect(after_event["data"].value("control_point_count", 0) == 3, "imported points present");

  CmdResult deleted_obs =
      run_cmd({isat_edit, "delete-obs", "--sparse", sparse.string(), "--project", project.string(),
               "--gcp-id", "1", "--image-id", "1"});
  expect(deleted_obs.code == 0, "delete-obs succeeds");
  CmdResult deleted_gcp = run_cmd({isat_edit, "delete-gcp", "--sparse", sparse.string(),
                                   "--project", project.string(), "--gcp-id", "1"});
  expect(deleted_gcp.code == 0, "delete-gcp succeeds");
  CmdResult after_delete = run_cmd({isat, "inspect-edit", "--project", project.string()});
  json deleted_event = last_event(after_delete.out, &parse_error);
  expect(deleted_event["data"].value("control_point_count", 0) == 2, "deleted gcp removed");

  CmdResult missing =
      run_cmd({isat, "inspect-edit", "--project", (root / "missing.json").string()});
  json missing_event = last_event(missing.out, &parse_error);
  expect(missing.code == 1 && missing_event.value("code", "") == "missing_project",
         "missing project is runtime failure");

  fs::remove_all(root);
  if (g_fails) {
    std::cerr << g_fails << " checks failed\n";
    return 1;
  }
  std::cout << "test_isat_edit_agent ok\n";
  return 0;
}
