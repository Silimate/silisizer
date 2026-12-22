// Silisizer: resize operator-level cells to resolve timing violations
// Copyright (c) 2024, Silimate Inc.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.

#include <iostream>

#include "Silisizer.h"
#include "sta/StaMain.hh"
#include "StaConfig.hh"  // TCL_READLINE
#include "StringUtil.hh"
#include "backward.hpp"
#include <csignal>
#include <filesystem>
#include <stdlib.h>
#include <string>

#include <tcl.h>
#if TCL_READLINE
  #include <tclreadline.h>
#endif

#if defined(__APPLE__)
  #include <mach-o/dyld.h>
  #include <sys/param.h>
#endif

namespace fs = std::filesystem;

using namespace silisizer;
static int silisizerTclAppInit(Tcl_Interp *interp);

char *
findCmdLineKey(int &argc,
	       char *argv[],
	       const char *key)
{
  for (int i = 1; i < argc; i++) {
    char *arg = argv[i];
    if (sta::stringEq(arg, key) && i + 1 < argc) {
      char *value = argv[i + 1];
      // Remove key and value from argv.
      for (int j = i + 2; j < argc; j++, i++)
	argv[i] = argv[j];
      argc -= 2;
      argv[argc] = nullptr;
      return value;
    }
  }
  return nullptr;
}

int
parseThreadsArg(int &argc,
		char *argv[])
{
  char *thread_arg = findCmdLineKey(argc, argv, "-threads");
  if (thread_arg) {
    if (sta::stringEqual(thread_arg, "max"))
      return sta::processorCount();
    else if (sta::isDigits(thread_arg))
      return atoi(thread_arg);
    else
      fprintf(stderr,"Warning: -threads must be max or a positive integer.\n");
  }
  return 1;
}

static void showUsage(char *prog) {
  printf("Usage: %s [-help] [-version] [-threads count|max] cmd_file\n",
         prog);
  printf("  -help              show help and exit\n");
  printf("  -version           show version and exit\n");
  printf("  -threads count|max use count threads\n");
  printf("  cmd_file           source cmd_file and exit\n");
}

// Swig uses C linkage for init functions.
extern "C" {
extern int Silisizer_Init(Tcl_Interp *interp);
extern int Sta_Init(Tcl_Interp *interp);
}

namespace sta {
extern const char *silisizer_tcl_inits[];
extern const char *tcl_inits[];
#if TCL_READLINE
// tclreadline Tcl scripts (Setup + Completer + completer hookup) encoded into
// the executable by TclEncode.tcl (see SilisizerTclReadlineInitVar.cc).
extern const char *tclreadline_inits[];
#endif
}  // namespace sta

// "Arguments" passed to staTclAppInit.
static int silisizer_argc;
static char **silisizer_argv;
static Silisizer *sizer = nullptr;

// Tcl command wrapper for sta::silisize. It parses convergence/selection policy
// flags and borrows the workdir string from objv for the duration of this call.
static int silisizeTclCmd(ClientData,
                          Tcl_Interp *interp,
                          int objc,
                          Tcl_Obj *const objv[]) {
  bool upsize_all = false;
  bool stop_on_wns_stall = false;
  bool upsize_least = false;
  const char *workdir = nullptr;

  for (int i = 1; i < objc; i++) {
    std::string arg = Tcl_GetString(objv[i]);
    if (arg == "-all")
      upsize_all = true;
    else if (arg == "-wns")
      stop_on_wns_stall = true;
    else if (arg == "-least")
      upsize_least = true;
    else if (!arg.empty() && arg[0] == '-') {
      std::string message =
          "unknown option \"" + arg + "\": must be -all, -wns or -least";
      Tcl_SetObjResult(interp, Tcl_NewStringObj(message.c_str(), -1));
      return TCL_ERROR;
    } else if (!workdir)
      workdir = Tcl_GetString(objv[i]);
    else {
      Tcl_WrongNumArgs(interp, 1, objv, "?-all? ?-wns? ?-least? workdir");
      return TCL_ERROR;
    }
  }

  if (!workdir) {
    Tcl_WrongNumArgs(interp, 1, objv, "?-all? ?-wns? ?-least? workdir");
    return TCL_ERROR;
  }

  int status =
      sizer->silisize(workdir, upsize_all, stop_on_wns_stall, upsize_least);
  if (status != 0) {
    std::string message =
        "silisize failed with status " + std::to_string(status);
    Tcl_SetObjResult(interp, Tcl_NewStringObj(message.c_str(), -1));
    return TCL_ERROR;
  }
  Tcl_SetObjResult(interp, Tcl_NewIntObj(status));
  return TCL_OK;
}

// Tcl command wrapper for sta::insert_buffers, run after sizing.
static int insertBuffersTclCmd(ClientData,
                               Tcl_Interp *interp,
                               int objc,
                               Tcl_Obj *const objv[]) {
  if (objc != 3) {
    Tcl_WrongNumArgs(interp, 1, objv, "workdir buffer_cell");
    return TCL_ERROR;
  }
  int count = sizer->insertBuffers(Tcl_GetString(objv[1]), Tcl_GetString(objv[2]));
  if (count < 0) {
    Tcl_SetObjResult(interp, Tcl_NewStringObj("insert_buffers failed", -1));
    return TCL_ERROR;
  }
  Tcl_SetObjResult(interp, Tcl_NewIntObj(count));
  return TCL_OK;
}

void dump_icg_json(const char *path) {
  silisizer::dumpIcgJson(path);
}

void segv_call_fn() {
  int a;
  a = 6;
  a += 4;
  a -= 2;
  a /= 2;
  raise(SIGSEGV);
  printf("segv a: %d", a);
}

void test_abrt() { raise(SIGABRT); }
void test_segv() {
  printf("About to raise segfault\n");
  segv_call_fn();
}

// Flush stdout/stderr 
void signalHandler(int signo) {
  fflush(stderr);
  fflush(stdout);
  backward::SignalHandling sh;
  raise(SIGABRT);
}

void trySetTclLibEnv() {
  // Tcl assumes installations are where the prefix is, which is not true as
  // Tcl is relocated as part of Silisizer wheel installations.
  //
  // If _SILISIZER_NO_SET_TCL_LIBRARY is set, this function does nothing and
  // returns immediately.
  //
  // Otherwise, it checks if there's a directory named tcllib in the same
  // directory as the silisizer executable and sets it to that directory if it
  // exists. If it does not exist, nothing happens. This overrides any
  // TCL_LIBRARY value that may be set in the environment.
  //
  // Only works on macOS and Linux, but these are the only platforms that
  // we build wheels for. Does nothing otherwise.
  const char *tcl_library_path = getenv("_SILISIZER_NO_SET_TCL_LIBRARY");
  if (tcl_library_path != NULL) { // man getenv says NULL = unset
    // will fall back to user's set TCL_LIBRARY
    return;
  }
#if defined(__APPLE__)
  uint32_t bufSize = MAXPATHLEN;
  char executable_path_cstr[MAXPATHLEN];
  if (_NSGetExecutablePath(executable_path_cstr, &bufSize) == 0) {
    fs::path executable_path(executable_path_cstr);
    fs::path tcllib = executable_path.parent_path() / "tcllib";
    if (fs::is_directory(tcllib)) {
      setenv("TCL_LIBRARY", tcllib.c_str(), /* overwrite */ 1);
    }
  }
#elif defined(__linux__)
  std::error_code ec;
  fs::path executable = fs::read_symlink(fs::path("/proc/self/exe"), ec);
  if (ec.value() == 0) {
    fs::path tcllib = executable.parent_path() / "tcllib";
    if (fs::is_directory(tcllib)) {
      setenv("TCL_LIBRARY", tcllib.c_str(), /* overwrite */ 1);
    }
  }
#endif
  // Best-effort, we only support these two platforms for now.
}

int main(int argc, char *argv[]) {
  signal(SIGSEGV, signalHandler);
  signal(SIGFPE, signalHandler);
  signal(SIGINT, signalHandler);
  signal(SIGABRT, signalHandler);
  trySetTclLibEnv();
  sizer = new Silisizer();
  sta::initSta();
  sta::Sta::setSta(sizer);
  sizer->makeComponents();

  silisizer_argc = argc;
  silisizer_argv = argv;
  // Set argc to 1 so Tcl_Main doesn't source any files.
  // Tcl_Main never returns.
  Tcl_Main(1, argv, silisizerTclAppInit);
  return 0;
}

// Tcl init executed inside Tcl_Main.
static int silisizerTclAppInit(Tcl_Interp *interp) {
  std::cout << "Silimate Silisizer executable" << std::endl;
  int argc = silisizer_argc;
  char **argv = silisizer_argv;

  // source init.tcl
  if (Tcl_Init(interp) == TCL_ERROR) {
    printf("Error: Tcl_Init failed: %s\n", Tcl_GetStringResult(interp));
    printf("Set TCL_LIBRARY to the directory containing init.tcl\n");
    return TCL_ERROR;
  }

#if TCL_READLINE
  // Initialize the C side of tclreadline and register it as a static package.
  // The library is linked into this binary (reachable via the executable's
  // RPATH in a packaged install), so the Tcl scripts below skip their own
  // dlopen of libtclreadline.
  if (Tclreadline_Init(interp) == TCL_ERROR)
    return TCL_ERROR;
  Tcl_StaticPackage(interp, "tclreadline", Tclreadline_Init, Tclreadline_SafeInit);

  // The tclreadline Tcl scripts (the interactive ::tclreadline::Loop defined in
  // tclreadlineSetup.tcl plus the command completer in tclreadlineCompleter.tcl)
  // are compiled directly into this binary as sta::tclreadline_inits, so there
  // is no external tclreadlineInit.tcl/Setup.tcl to locate at run time. Decode
  // and evaluate them now; on failure we fall back to Tcl_Main's plain REPL.
  //
  // Tclreadline_Init() above already created the read-only ::tclreadline::library
  // variable, so the scripts skip their own dlopen of libtclreadline (which is
  // statically linked here anyway).
  char *tclreadline_init = sta::unencode(sta::tclreadline_inits);
  if (Tcl_Eval(interp, tclreadline_init) != TCL_OK)
    fprintf(stderr, "tclreadline: embedded init failed: %s\n",
            Tcl_GetStringResult(interp));
  delete [] tclreadline_init;
#endif

  // Define swig commands.
  Silisizer_Init(interp);
  Tcl_CreateObjCommand(interp,
                       "sta::silisize",
                       silisizeTclCmd,
                       nullptr,
                       nullptr);
  Tcl_CreateObjCommand(interp,
                       "sta::insert_buffers",
                       insertBuffersTclCmd,
                       nullptr,
                       nullptr);
  Sta_Init(interp);

  sta::Sta *sta = sta::Sta::sta();
  sta->setTclInterp(interp);
  int thread_count = parseThreadsArg(argc, argv);
  sta->setThreadCount(thread_count);

  // Eval encoded sta TCL sources.
  sta::evalTclInit(interp, sta::tcl_inits);
  sta::evalTclInit(interp, sta::silisizer_tcl_inits);

  // Import exported commands from sta namespace to global namespace.
  Tcl_Eval(interp, "sta::define_sta_cmds");
  Tcl_Eval(interp, "namespace import sta::*");

  bool exit_after_cmd_file = sta::findCmdLineFlag(argc, argv, "-exit");

  if (argc > 2 || (argc > 1 && argv[1][0] == '-'))
    showUsage(argv[0]);
  else {
    if (argc == 2) {
      char *cmd_file = argv[1];
      if (cmd_file) {
        int result = sta::sourceTclFile(cmd_file, false, false, interp);
        if (exit_after_cmd_file) {
          int exit_code = (result == TCL_OK) ? EXIT_SUCCESS : EXIT_FAILURE;
          exit(exit_code);
        }
      }
    }
  }
#if TCL_READLINE
  // Only enter the tclreadline loop if it actually loaded above. Otherwise fall
  // back to Tcl_Main's built-in interactive REPL so the binary stays usable.
  if (Tcl_Eval(interp, "info procs ::tclreadline::Loop") == TCL_OK
      && Tcl_GetStringResult(interp)[0] != '\0') {
    Tcl_Eval(interp, "proc ::tclreadline::prompt1 {} { return {% } }");
    Tcl_Eval(interp, "proc ::tclreadline::prompt2 {} { return {> } }");
    return Tcl_Eval(interp, "::tclreadline::Loop");
  }
  return TCL_OK;
#else
  return TCL_OK;
#endif
}
