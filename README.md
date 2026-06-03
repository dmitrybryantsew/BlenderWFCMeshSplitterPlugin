# WFC Mesh Slicer for Blender

A Blender add-on for slicing mesh objects into grid-based components that can be used in Wave Function Collapse (WFC) workflows.

The add-on adds a **WFC Mesh Slicer** panel to the 3D Viewport sidebar. It can split a selected mesh into cube-aligned cells, store grid metadata on generated parts, analyze neighbor connections, export those connections as JSON, and reconstruct placed components from a saved JSON file.

## Features

- Slice selected mesh objects into WFC-ready components.
- Basic grid slicing with configurable resolution.
- Snapped grid slicing with explicit X/Y/Z cell size.
- Optional guide cubes to visualize slice boundaries.
- Cleanup controls for discarding very small generated parts.
- Connection analysis for adjacent cells in six directions.
- JSON export of component grid positions and neighbor links.
- Reconstruction from WFC JSON using a source component collection.
- Optional joining of reconstructed parts into one mesh.
- Manual multi-pass solidify utility for removing internal faces.

## Requirements

- Blender 4.0 or newer.
- Python bundled with Blender.

The included installer script currently targets Blender `4.5` on Windows. If you use another Blender version, update `self.blender_version` in `install_addon.py` or install manually.

## Installation

### Manual installation

1. Download or clone this repository.
2. Copy this folder into Blender's user add-ons directory.
3. Open Blender.
4. Go to **Edit > Preferences > Add-ons**.
5. Search for **WFC Mesh Slicer**.
6. Enable the add-on.

### Windows helper script

From this repository directory:

```powershell
python install_addon.py install
```

Then enable the add-on in Blender preferences.

## Usage

1. Select a mesh object in Blender.
2. Open the 3D Viewport sidebar with `N`.
3. Go to the **WFC** tab.
4. Use **Basic Grid Slicing** or **Snapped Grid Slicing** to create component meshes.
5. Run **Analyze Component Connections** to write a `wfc_connections_*.json` file beside the current `.blend` file.
6. Use **Reconstruct from JSON** to place components back from a saved connection file.

## Output

Generated slice objects are placed into collections named after the source object. The add-on stores grid metadata such as `wfc_grid_indices` on generated objects so the analysis and reconstruction tools can identify each cell's position.

Connection JSON includes each component's grid position and links to neighboring components along the positive and negative X, Y, and Z axes.

## Notes

This tool is intended for preparing and inspecting WFC source modules inside Blender. Complex meshes and high grid resolutions can create many boolean operations, so start with a coarse grid and increase resolution gradually.
