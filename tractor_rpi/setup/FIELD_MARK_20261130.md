# Operator mark command — November 30, 2026

`field_mark.sh` defines `mark "note"` for al's interactive Bash shell. It writes
an Eastern ISO timestamp and the note to:

`/home/al/field_logs/YYYY-MM-DD/operator_notes_YYYY-MM-DD.txt`

The Eastern date is selected on each invocation, matching the recorder's daily
directory even across midnight. It appends; it never overwrites prior notes.
Run as al without sudo. The former MARK_LOG_DIR override is intentionally not
used, so a stale environment variable cannot redirect notes away from telemetry.
Existing historical note files are preserved. Notes are separate from sealed
telemetry segments and do not change their checksums.

## Install in the current PuTTY session

Pull GitHub, then back up and replace only the standalone `mark()` definition
matching the supplied .bashrc. The command refuses zero/multiple matches unless
the exact source line is already present. It checks Bash syntax before replacing
the live file, then reloads the current shell. Other .bashrc content is retained.

```bash
cd /home/al/tractor2025 && git pull --ff-only origin main && python3 -c 'from pathlib import Path; import re,datetime,subprocess; p=Path.home()/".bashrc"; old=p.read_text(); source="source /home/al/tractor2025/tractor_rpi/setup/field_mark.sh"; pattern=r"(?m)^mark\(\)\s*\{\s*\n.*?^\}\s*$"; matches=list(re.finditer(pattern,old,re.S)); assert len(matches)==1 or (not matches and source in old),"Expected one mark() function; .bashrc unchanged"; new=re.sub(pattern,lambda m:source,old,count=1,flags=re.S) if matches else old; stamp=datetime.datetime.now().strftime("%Y%m%dT%H%M%S%f"); backup=p.with_name(".bashrc.before-mark-"+stamp); backup.write_bytes(p.read_bytes()); temp=p.with_name(".bashrc.mark-new-"+stamp); temp.write_text(new); subprocess.run(["bash","-n",str(temp)],check=True); temp.chmod(p.stat().st_mode); temp.replace(p); print("Backup:",backup)' && source ~/.bashrc && mark "Field marker ready"
```

Examples while parked at the laptop:

```bash
mark "Engine starting"
mark "CW square complete; PAUSE"
mark "CCW square complete; parked, engine off"
```

These are command-entry timestamps. If entered after a maneuver, state its
approximate actual time in the note. Do not use a laptop while driving.

No service restart, firmware change or new logger is involved. The command does
not add an event to recorder IPC; its text file must be included when exporting
the day's run. Current archive recipes that select only telemetry/preflight/
pilog files must also include `operator_notes_*.txt`.

To undo the shell edit, restore the printed .bashrc backup and reload the shell.
This does not delete already-written notes.
