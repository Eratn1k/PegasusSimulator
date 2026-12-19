"""
| File: ardupilot_launch_tool.py
| Author: Tomer Tip (tomerT1212@gmail.com)
| Description: Defines an auxiliary tool to launch the Ardupilot process in the background
| License: BSD-3-Clause. Copyright (c) 2024, Tomer Tip. All rights reserved.
"""

# System tools used to launch the ardupilot process in the brackground
import os
import signal
import tempfile
import subprocess
import psutil


class ArduPilotLaunchTool:
    """
    A class that manages the start/stop of a ardupilot process. It requires only the path to the Ardupilot installation (assuming that
    Ardupilot was already built with 'make ardupilot_sitl_default none'), the vehicle id and the vehicle model. 
    """

    def __init__(
        self,
        ardupilot_dir,
        vehicle_id: int = 0,
        ardupilot_model: str = "gazebo-iris",
        show_console: bool = None,
    ):
        """Construct the ArduPilotLaunchTool object

        Args:
            ardupilot_dir (str): A string with the path to the Ardupilot-Autopilot directory
            vehicle_id (int): The ID of the vehicle. Defaults to 0.
            ardupilot_model (str): The vehicle model. Defaults to "gazebo-iris".
            show_console (bool, optional): Launch inside an xterm window with MAVProxy --console.
                Defaults to False (or env var ARDUPILOT_SHOW_CONSOLE=1) to minimize multi-drone overhead.
        """

        # Attribute that will hold the ardupilot process once it is running
        self.ardupilot_process = None
        self._log_file = None

        # The vehicle id (used for the mavlink port open in the system)
        self.vehicle_id = vehicle_id

        # Configurations to whether autostart ardupilot (SITL) automatically or have the user launch it manually on another
        # terminal
        self.ardupilot_dir = ardupilot_dir

        # Ardupilot frame
        self.ardupilot_model = ardupilot_model

        # Ardupilot FDM communication type:
        self.model = "JSON"

        if show_console is None:
            show_console = os.environ.get("ARDUPILOT_SHOW_CONSOLE", "0").lower() in ("1", "true", "yes")
        self.show_console = bool(show_console)
        
        # Create a temporary filesystem for ardupilot to write data to/from (and modify the origin rcS files)
        self.root_fs = tempfile.TemporaryDirectory()

        # Set the environement variables that let Ardupilot know which vehicle model to use internally
        self.environment = os.environ

    def _sitl_already_exists(self):
        return os.path.exists(f'{self.ardupilot_dir}/build/sitl/bin/arducopter')
    
    def _get_vehicle_frame(self):
        return self.ardupilot_model

    def _build_env(self):
        subprocess_env = dict(self.environment)
        if "PYTHONPATH" in subprocess_env:
            # Filter out any paths containing isaacsim python directories
            paths = subprocess_env["PYTHONPATH"].split(os.pathsep)
            filtered_paths = [p for p in paths if "isaacsim" not in p]
            if filtered_paths:
                subprocess_env["PYTHONPATH"] = os.pathsep.join(filtered_paths)
            else:
                del subprocess_env["PYTHONPATH"]
        return subprocess_env
    
    def launch_ardupilot(self):
        """
        Method that will launch an ardupilot instance with the specified configuration.
        Runs headlessly (no xterm / --console) with MAVProxy in --daemon mode by default
        so multiple drones can train concurrently with low overhead.
        """
        command = [
            "python3", f"{self.ardupilot_dir}/Tools/autotest/sim_vehicle.py",
            "-v", "ArduCopter",
            "-f", f"{self._get_vehicle_frame()}",
            "--model", f"{self.model}",
            "-I", f"{self.vehicle_id}",
            "--sysid", f"{self.vehicle_id + 1}",
            "--out", f"udp:127.0.0.1:{14550 + self.vehicle_id * 10}",
            "--out", f"udp:127.0.0.1:{14556 + self.vehicle_id * 10}",
        ]
        if self._sitl_already_exists():
            command.append("--no-rebuild")

        subprocess_env = self._build_env()

        if self.show_console:
            command.append("--console")
            term_command = f"{' '.join(command)}; exec bash"
            self.ardupilot_process = subprocess.Popen(
                ["xterm", "-hold", "-e", "bash", "-c", term_command],
                cwd=self.root_fs.name,
                shell=False,
                env=subprocess_env,
                start_new_session=True,
            )
            return

        # Headless mode: keep MAVProxy running for UDP forwarding without a terminal/GUI.
        command.extend(["--mavproxy-args", "--daemon"])
        log_path = os.path.join(self.root_fs.name, f"ardupilot_v{self.vehicle_id}.log")
        self._log_file = open(log_path, "w", encoding="utf-8")
        self.ardupilot_process = subprocess.Popen(
            command,
            cwd=self.root_fs.name,
            shell=False,
            env=subprocess_env,
            stdin=subprocess.DEVNULL,
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def kill_ardupilot(self):
        """
        Method that will kill ONLY this vehicle's ardupilot / mavproxy process tree,
        leaving sibling drone instances untouched.
        """
        proc = self.ardupilot_process
        self.ardupilot_process = None
        if proc is not None:
            pid = proc.pid
            # Terminate children (arducopter, mavproxy) belonging to this sim_vehicle.py first
            try:
                parent = psutil.Process(pid)
                children = parent.children(recursive=True)
                for child in children:
                    try:
                        child.terminate()
                    except psutil.NoSuchProcess:
                        pass
                parent.terminate()
                _, alive = psutil.wait_procs(children + [parent], timeout=2.0)
                for p in alive:
                    try:
                        p.kill()
                    except psutil.NoSuchProcess:
                        pass
            except psutil.NoSuchProcess:
                pass
            except Exception:
                # Fallback: kill only this process's own process group
                try:
                    os.killpg(pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    os.killpg(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            try:
                proc.wait(timeout=1.0)
            except Exception:
                pass

        if self._log_file is not None:
            try:
                self._log_file.close()
            except Exception:
                pass
            self._log_file = None

    def __del__(self):
        """
        If the ardupilot process is still running when the Ardupilot launch tool object is wiped from memory, then make sure
        we kill the ardupilot instance so we don't end up with hanged ardupilot instances
        """

        # Make sure the Ardupilot process gets killed
        if self.ardupilot_process is not None:
            self.kill_ardupilot()

        # Make sure we clean the temporary filesystem used for the simulation
        try:
            self.root_fs.cleanup()
        except Exception:
            pass


# ---- Code used for debugging the ardupilot tool ----
def main():

    ardupilot_tool = ArduPilotLaunchTool(os.environ["HOME"] + "/ardupilot")
    print("Launching ArduPilot")
    ardupilot_tool.launch_ardupilot()
    
    import time
    
    # print("Killing ArduPilot in 5")
    time.sleep(3000)
    # ardupilot_tool.kill_ardupilot()


if __name__ == "__main__":
    main()