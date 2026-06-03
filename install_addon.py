#!/usr/bin/env python3
"""
Blender Addon Installer
Automatically copies addon files to Blender's user addons directory
"""

import os
import shutil
import sys
from pathlib import Path


class BlenderAddonInstaller:
    def __init__(self):
        self.blender_version = "4.5"
        self.addon_name = "wfc_plugin"

        # Define paths
        self.user_home = Path.home()
        self.blender_addons_dir = self.user_home / "AppData" / "Roaming" / "Blender Foundation" / "Blender" / self.blender_version / "scripts" / "addons"
        self.source_dir = Path.cwd()  # Current working directory
        self.target_dir = self.blender_addons_dir / self.addon_name

    def check_blender_path(self):
        """Check if Blender addons directory exists"""
        if not self.blender_addons_dir.exists():
            print(f"❌ Blender addons directory not found: {self.blender_addons_dir}")
            print("Make sure Blender 4.4 is installed and has been run at least once.")
            return False

        print(f"✅ Found Blender addons directory: {self.blender_addons_dir}")
        return True

    def find_addon_files(self):
        """Find all Python files that should be copied"""
        addon_files = []

        # Look for common addon file patterns
        patterns = [
            "__init__.py",
            "*.py",
        ]

        for pattern in patterns:
            if pattern == "*.py":
                # Find all .py files in current directory
                for py_file in self.source_dir.glob("*.py"):
                    if py_file.name not in ["install_addon.py", "setup.py"]:  # Skip installer scripts
                        addon_files.append(py_file)
            else:
                # Find specific files
                file_path = self.source_dir / pattern
                if file_path.exists():
                    addon_files.append(file_path)

        return addon_files

    def backup_existing(self):
        """Backup existing addon if it exists"""
        if self.target_dir.exists():
            backup_dir = self.target_dir.with_suffix(".backup")
            if backup_dir.exists():
                shutil.rmtree(backup_dir)

            print(f"📦 Backing up existing addon to: {backup_dir}")
            shutil.move(str(self.target_dir), str(backup_dir))

    def install_addon(self):
        """Copy addon files to Blender directory"""
        # Check if Blender directory exists
        if not self.check_blender_path():
            return False

        # Find files to copy
        addon_files = self.find_addon_files()
        if not addon_files:
            print("❌ No addon files found in current directory!")
            print("Make sure you have __init__.py or other .py files in this folder.")
            return False

        print(f"📁 Found {len(addon_files)} addon files:")
        for file in addon_files:
            print(f"   - {file.name}")

        # Backup existing addon
        self.backup_existing()

        # Create target directory
        self.target_dir.mkdir(parents=True, exist_ok=True)
        print(f"📂 Created addon directory: {self.target_dir}")

        # Copy files
        copied_files = 0
        for source_file in addon_files:
            target_file = self.target_dir / source_file.name
            try:
                shutil.copy2(source_file, target_file)
                print(f"✅ Copied: {source_file.name}")
                copied_files += 1
            except Exception as e:
                print(f"❌ Failed to copy {source_file.name}: {e}")

        if copied_files > 0:
            print(f"\n🎉 Successfully installed addon '{self.addon_name}'!")
            print(f"📍 Location: {self.target_dir}")
            print("\n📋 Next steps:")
            print("1. Open Blender")
            print("2. Go to Edit → Preferences → Add-ons")
            print(f"3. Search for '{self.addon_name}' or 'WFC Model Splitter'")
            print("4. Enable the addon by checking the checkbox")
            print("5. The WFC panel will appear in 3D Viewport sidebar (press N)")
            return True
        else:
            print("❌ No files were copied successfully!")
            return False

    def uninstall_addon(self):
        """Remove the addon from Blender directory"""
        if self.target_dir.exists():
            print(f"🗑️ Removing addon: {self.target_dir}")
            shutil.rmtree(self.target_dir)
            print("✅ Addon uninstalled successfully!")

            # Restore backup if it exists
            backup_dir = self.target_dir.with_suffix(".backup")
            if backup_dir.exists():
                print(f"📦 Restoring backup from: {backup_dir}")
                shutil.move(str(backup_dir), str(self.target_dir))
        else:
            print("❌ Addon not found - nothing to uninstall")

    def list_addons(self):
        """List all installed addons"""
        if not self.blender_addons_dir.exists():
            print("❌ Blender addons directory not found")
            return

        print(f"📋 Installed addons in {self.blender_addons_dir}:")
        for item in self.blender_addons_dir.iterdir():
            if item.is_dir():
                init_file = item / "__init__.py"
                if init_file.exists():
                    print(f"   📁 {item.name}")
                    # Try to read bl_info
                    try:
                        with open(init_file, 'r', encoding='utf-8') as f:
                            content = f.read()
                            if 'bl_info' in content:
                                # Extract name from bl_info (simple approach)
                                lines = content.split('\n')
                                for line in lines:
                                    if '"name"' in line and ':' in line:
                                        name = line.split(':')[1].strip().strip('"').strip(',')
                                        print(f"      └─ {name}")
                                        break
                    except:
                        pass


def main():
    installer = BlenderAddonInstaller()

    if len(sys.argv) < 2:
        print("🛠️ Blender Addon Installer")
        print("\nUsage:")
        print("  python install_addon.py install   - Install addon to Blender")
        print("  python install_addon.py uninstall - Remove addon from Blender")
        print("  python install_addon.py list      - List installed addons")
        return

    command = sys.argv[1].lower()

    if command == "install":
        installer.install_addon()
    elif command == "uninstall":
        installer.uninstall_addon()
    elif command == "list":
        installer.list_addons()
    else:
        print(f"❌ Unknown command: {command}")
        print("Available commands: install, uninstall, list")


if __name__ == "__main__":
    main()