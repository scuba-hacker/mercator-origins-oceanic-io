Import ("env")

# Keeps a copy of every built .elf/.bin pair in build-archive/.
#
# espcoredump.py can only decode a core dump against the exact ELF that was
# running when the panic happened, and PlatformIO overwrites the ELF on every
# build. Without this, a dump captured on a dive is undecodable.
#
# This must be a post: script. The platform's main.py creates the .bin node via
# env.ElfToBin(); a pre: script running before that attaches AddPostAction to a
# bare File node with no builder, which never fires on a normal rebuild.

import os, shutil, subprocess, datetime


def archive_build_artifacts(source, target, env):
    project_dir = env.get("PROJECT_DIR")
    build_dir = env.subst("$BUILD_DIR")
    progname = env.subst("$PROGNAME")

    archive_dir = os.path.join(project_dir, "build-archive")
    os.makedirs(archive_dir, exist_ok=True)

    # Tag with the commit so an archived pair traces back to source. "-dirty"
    # means the tree had uncommitted changes and the build cannot be recreated
    # from the SHA alone.
    try:
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"],
                             cwd=project_dir, capture_output=True,
                             text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain"],
                               cwd=project_dir, capture_output=True,
                               text=True, check=True).stdout.strip()
        tag = sha + ("-dirty" if dirty else "")
    except Exception:
        tag = "nogit"

    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    prefix = f"{stamp}_{tag}"

    archived = []
    for ext in (".elf", ".bin"):
        src = os.path.join(build_dir, progname + ext)
        if os.path.exists(src):
            dst = os.path.join(archive_dir, prefix + ext)
            shutil.copy2(src, dst)
            archived.append(os.path.basename(dst))

    if archived:
        print(f"Archived build artifacts to build-archive/: {', '.join(archived)}")
    else:
        print("WARNING: no build artifacts found to archive")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", archive_build_artifacts)
