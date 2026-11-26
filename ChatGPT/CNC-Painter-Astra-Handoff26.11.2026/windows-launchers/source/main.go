package main

import (
	"archive/zip"
	"bytes"
	"embed"
	"errors"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"strings"
)

//go:embed model.zip painter.launch.py painter.srdf painter.rviz controllers.yaml open.py
var assets embed.FS
var action string

const share = "share/cnc_painter_description"

func run(dir, program string, args ...string) error {
	cmd := exec.Command(program, args...)
	cmd.Dir = dir
	cmd.Stdin, cmd.Stdout, cmd.Stderr = os.Stdin, os.Stdout, os.Stderr
	fmt.Println("Running", filepath.Base(program), strings.Join(args, " "))
	return cmd.Run()
}

func findPixi() (string, error) {
	if p, e := exec.LookPath("pixi"); e == nil {
		return p, nil
	}
	home, _ := os.UserHomeDir()
	for _, p := range []string{filepath.Join(home, ".pixi", "bin", "pixi.exe"), filepath.Join(os.Getenv("LOCALAPPDATA"), "Microsoft", "WinGet", "Links", "pixi.exe"), filepath.Join(os.Getenv("ProgramFiles"), "Pixi", "bin", "pixi.exe")} {
		if _, e := os.Stat(p); e == nil {
			return p, nil
		}
	}
	return "", errors.New("Pixi was not found. Run Install.exe; if Windows just installed Pixi, reopen Install.exe from Explorer")
}

func install(root string) error {
	locator := filepath.Join(os.Getenv("ProgramFiles(x86)"), "Microsoft Visual Studio", "Installer", "vswhere.exe")
	query := exec.Command(locator, "-products", "*", "-version", "[17.0,18.0)", "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath")
	output, queryErr := query.Output()
	if queryErr != nil || len(bytes.TrimSpace(output)) == 0 {
		if err := run(root, "winget", "install", "--id", "Microsoft.VisualStudio.2022.BuildTools", "--exact", "--override", "--wait --passive --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"); err != nil {
			return err
		}
	}
	pixi, e := findPixi()
	if e != nil {
		if e = run(root, "winget", "install", "--id", "prefix-dev.pixi", "--exact"); e != nil {
			return e
		}
		if pixi, e = findPixi(); e != nil {
			return e
		}
	}
	manifest := filepath.Join(root, "pixi.toml")
	if _, e = os.Stat(manifest); os.IsNotExist(e) {
		if e = run(root, pixi, "init", ".", "--channel", "https://prefix.dev/robostack-humble", "--channel", "conda-forge"); e != nil {
			return e
		}
	} else if e != nil {
		return e
	}
	// Reuse an existing working ROS installation before requesting changes.
	check := []string{"run", "python", "-c", "from ament_index_python.packages import get_package_prefix as p; [p(n) for n in ('moveit','rviz2','ros2controlcli','joint_state_broadcaster','joint_trajectory_controller','robot_state_publisher','controller_manager','hardware_interface')]; from ros2launch import api"}
	if run(root, pixi, check...) == nil {
		return nil
	}
	args := []string{"add", "ros-humble-desktop", "ros-humble-moveit", "ros-humble-ros2-control", "ros-humble-ros2-controllers"}
	if e = run(root, pixi, args...); e != nil {
		return e
	}
	return run(root, pixi, check...)
}

func create(root string) error {
	dst := filepath.Join(root, "painter-simulation")
	if _, e := os.Stat(dst); e == nil {
		if _, e = os.Stat(filepath.Join(dst, "open.py")); e == nil {
			fmt.Println("Existing project retained:", dst)
			return nil
		}
		return fmt.Errorf("folder already exists and is incomplete: %s", dst)
	} else if !os.IsNotExist(e) {
		return e
	}
	tmp, e := os.MkdirTemp(root, ".painter-create-")
	if e != nil {
		return e
	}
	defer os.RemoveAll(tmp)
	blob, e := assets.ReadFile("model.zip")
	if e != nil {
		return e
	}
	zr, e := zip.NewReader(bytes.NewReader(blob), int64(len(blob)))
	if e != nil {
		return e
	}
	for _, f := range zr.File {
		p := filepath.Join(tmp, filepath.FromSlash(f.Name))
		if e = os.MkdirAll(filepath.Dir(p), 0755); e != nil {
			return e
		}
		r, e := f.Open()
		if e != nil {
			return e
		}
		data, e := io.ReadAll(r)
		r.Close()
		if e != nil {
			return e
		}
		if e = os.WriteFile(p, data, 0644); e != nil {
			return e
		}
	}
	for _, name := range []string{"open.py", "painter.launch.py", "painter.srdf", "controllers.yaml", "painter.rviz"} {
		data, e := assets.ReadFile(name)
		if e != nil {
			return e
		}
		p := filepath.Join(tmp, share, name)
		if name == "open.py" {
			p = filepath.Join(tmp, name)
		}
		if e = os.WriteFile(p, data, 0644); e != nil {
			return e
		}
	}
	if e = os.Rename(tmp, dst); e != nil {
		return e
	}
	fmt.Println("Created", dst)
	return nil
}

func start() error {
	home, e := os.UserHomeDir()
	if e != nil {
		return e
	}
	root := filepath.Join(home, "cnc-painter")
	if e = os.MkdirAll(root, 0755); e != nil {
		return e
	}
	exe, e := os.Executable()
	if e != nil {
		return e
	}
	bundle := filepath.Dir(exe)
	switch action {
	case "install":
		return install(root)
	case "create":
		return create(bundle)
	case "open":
		script := filepath.Join(bundle, "painter-simulation", "open.py")
		if _, e = os.Stat(script); e != nil {
			return errors.New("Project missing. Run Create.exe first")
		}
		pixi, e := findPixi()
		if e != nil {
			return e
		}
		return run(root, pixi, "run", "python", script)
	}
	return errors.New("Unknown launcher")
}

func main() {
	e := start()
	if e != nil {
		fmt.Fprintln(os.Stderr, "Error:", e)
	} else {
		fmt.Println("Finished.")
	}
	fmt.Println("Press Enter to close.")
	fmt.Scanln()
	if e != nil {
		os.Exit(1)
	}
}
