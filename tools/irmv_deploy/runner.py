"""Explicit command execution for the SDK installer.

Every command is a list of arguments. There is no shell, so paths with spaces
and arguments that begin with a dash stay one word. A dry-run records the
command and returns an empty successful result instead of spawning anything.
"""

from __future__ import annotations

import os
import shlex
import subprocess
from dataclasses import dataclass
from typing import Mapping, Sequence


class CommandError(RuntimeError):
    """A command returned a non-zero status or could not be started."""

    def __init__(self, argv: Sequence[str], result: "Result") -> None:
        self.argv = list(argv)
        self.result = result
        detail = result.stderr.strip() or result.stdout.strip()
        message = f"command failed ({result.returncode}): {shlex.join(self.argv)}"
        if detail:
            message += f"\n{detail}"
        super().__init__(message)


@dataclass(frozen=True)
class Result:
    returncode: int
    stdout: str = ""
    stderr: str = ""


class Runner:
    def __init__(self, dry_run: bool = False, verbose: bool = False) -> None:
        self.dry_run = dry_run
        self.verbose = verbose
        self.commands: list[list[str]] = []

    def display(self, argv: Sequence[str]) -> str:
        return shlex.join(list(argv))

    def run(
        self,
        argv: Sequence[str],
        *,
        sudo: bool = False,
        user: str | None = None,
        cwd: str | os.PathLike[str] | None = None,
        env: Mapping[str, str] | None = None,
        input_text: str | None = None,
        check: bool = True,
        capture: bool = True,
        timeout: float | None = None,
    ) -> Result:
        command = list(argv)
        if user is not None:
            command = ["sudo", "-u", user, "--"] + command
        elif sudo and os.geteuid() != 0:
            command = ["sudo", "--"] + command
        self.commands.append(command)
        if self.dry_run:
            print("$ " + self.display(command))
            return Result(0)
        if self.verbose:
            print("$ " + self.display(command), flush=True)

        environment = None
        if env is not None:
            environment = dict(os.environ)
            environment.update(env)

        try:
            completed = subprocess.run(
                command,
                cwd=cwd,
                env=environment,
                input=input_text,
                text=True,
                capture_output=capture,
                timeout=timeout,
            )
        except FileNotFoundError as error:
            result = Result(127, "", str(error))
            if check:
                raise CommandError(command, result) from error
            return result
        except subprocess.TimeoutExpired as error:
            result = Result(124, "", str(error))
            if check:
                raise CommandError(command, result) from error
            return result

        stdout = completed.stdout or ""
        stderr = completed.stderr or ""
        result = Result(completed.returncode, stdout, stderr)
        if check and completed.returncode != 0:
            raise CommandError(command, result)
        return result

    def capture(self, argv: Sequence[str], **kwargs: object) -> str:
        return self.run(argv, capture=True, **kwargs).stdout

    def exists(self, argv: Sequence[str], **kwargs: object) -> bool:
        return self.run(argv, check=False, capture=True, **kwargs).returncode == 0
