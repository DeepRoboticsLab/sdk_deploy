set -eo pipefail
cd ~
test -d candidate/src
for name in "$@"; do
  case "$name" in
    ref*) root=orig ;;
    opt*) root=candidate ;;
    *) exit 2 ;;
  esac
  test ! -e "$name"
  mkdir "$name"
  cp -al "$root/src" "$name/"
  # Gains are edited only in this workspace, never in the source trees.
  dir="$name/src/S10_sdk_deploy/run_policy"
  for file in "$dir/s10_policy_runner.hpp" "$dir/s10_gains.cpp"; do
    if test -e "$file";then cp "$file" "$file.tmp";mv "$file.tmp" "$file";fi
  done
  bash bench3.sh "$name" 2
  sha256sum "$name"/install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy
done
