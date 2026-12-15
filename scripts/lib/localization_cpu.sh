# Both launchers can inherit the GUI's affinity, which limits nproc.
if (( $(nproc) >= 8 || $(getconf _NPROCESSORS_ONLN) >= 8 )); then
  export N01_LOC_CORE_CPU_SET="${N01_LOC_CORE_CPU_SET:-0-1}"
  export N01_LOC_AUX_CPU_SET="${N01_LOC_AUX_CPU_SET:-${N01_LOC_HELPER_CPU_SET:-2,6}}"
fi
# Use `exec taskset -c <mask> <cmd>` (self-affinity) rather than `taskset -pc $BASHPID`
# (which fails with EPERM under YAMA/restricted ptrace when a child modifies its parent).
N01_LOC_EXEC_PREFIX=()
if [[ -n "${N01_LOC_AUX_CPU_SET:-}" ]] && command -v taskset >/dev/null 2>&1; then
  N01_LOC_EXEC_PREFIX=(taskset -c "$N01_LOC_AUX_CPU_SET")
fi
