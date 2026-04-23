import os
import shapefile
import simplekml
from pyproj import Transformer, CRS
from colorama import init, Fore, Style
from tqdm import tqdm
import glob
from app_config import load_config, setup_logger

init(autoreset=True)
CYAN = Fore.CYAN + Style.BRIGHT; GREEN = Fore.GREEN + Style.BRIGHT
YELLOW = Fore.YELLOW + Style.BRIGHT; RED = Fore.RED + Style.BRIGHT
WHITE = Fore.WHITE + Style.BRIGHT; RESET = Style.RESET_ALL

def main():
    load_config()
    logger = setup_logger("shp_to_kml")
    print(f"\n{YELLOW}======================================================{RESET}")
    print(f"{CYAN}   SHAPEFILE TO KML (Dual Output Mode){RESET}")
    print(f"{YELLOW}======================================================{RESET}")
    
    # 1. Input
    user_input = input(f"\n{WHITE}Shapefile Path (.shp) or Folder: {RESET}").strip('"').strip("'")
    
    input_path = ""
    if os.path.isdir(user_input):
        files = glob.glob(os.path.join(user_input, "*.shp"))
        if files: input_path = files[0]
        else: print(f"{RED}[ERROR] No .shp file found.{RESET}"); return
    elif not os.path.exists(user_input):
        print(f"{RED}[ERROR] File not found.{RESET}"); return
    else:
        input_path = user_input

    if not input_path.lower().endswith(".shp"):
        print(f"{RED}[ERROR] Please select a .shp file.{RESET}"); return

    # 2. Setup Projection
    prj_path = input_path.replace(".shp", ".prj")
    transformer = None
    is_projected = False
    
    if os.path.exists(prj_path):
        try:
            with open(prj_path, 'r') as f: wkt = f.read()
            crs_src = CRS.from_wkt(wkt)
            print(f"{GREEN}   -> Projection Found: {crs_src.name}{RESET}")
            transformer = Transformer.from_crs(crs_src, "epsg:4326", always_xy=True)
            is_projected = True
        except Exception as e:
            logger.warning("PRJ parse error for %s: %s", prj_path, e)
            print(f"{RED}   [WARN] PRJ Error: {e}{RESET}")
    
    # 3. Read Shapefile
    sf = shapefile.Reader(input_path)
    shapes = sf.shapes()
    records = sf.records()
    
    # Check Coordinates of first point to Debug
    if shapes:
        first_pt = shapes[0].points[0]
        print(f"\n{YELLOW}   [DEBUG] Raw Coordinate: {first_pt}{RESET}")
        if first_pt[0] > 180 or first_pt[1] > 180:
            print(f"{CYAN}   -> Coordinates look like METERS (Projected).{RESET}")
            if not is_projected:
                print(f"{RED}   -> WARNING: .prj file missing but coordinates are huge! Result might fail.{RESET}")
        else:
            print(f"{CYAN}   -> Coordinates look like DEGREES (Lat/Lon).{RESET}")

    # Name Field Finder
    name_idx = -1
    fields = [f[0] for f in sf.fields[1:]]
    for i, f in enumerate(fields):
        if "name" in f.lower() or "id" in f.lower():
            name_idx = i; break

    # --- GENERATE 2 KML VERSIONS ---
    modes = ["Normal", "Swapped"]
    
    for mode in modes:
        print(f"\n{CYAN}Generating '{mode}' Version...{RESET}")
        kml = simplekml.Kml()
        kml.document.name = f"{os.path.basename(input_path)} ({mode})"

        for i, shp in enumerate(tqdm(shapes, desc="Converting", colour='yellow')):
            # Prepare Coords
            kml_coords = []
            for pt in shp.points:
                x, y = pt[0], pt[1]
                
                # Apply Projection if exists
                if transformer:
                    try:
                        lon, lat = transformer.transform(x, y)
                    except Exception as exc:
                        logger.warning("Coordinate transform failed for point %s: %s", pt, exc)
                        lon, lat = x, y
                else:
                    lon, lat = x, y
                
                # Apply Swap logic
                if mode == "Swapped":
                    # Flip Lon, Lat -> Lat, Lon
                    final_pt = (lat, lon)
                else:
                    final_pt = (lon, lat)
                
                kml_coords.append(final_pt)

            # Get Label
            label = records[i][name_idx] if name_idx != -1 else f"Feat {i+1}"
            
            # Create Geometry
            if shp.shapeType == shapefile.POINT:
                pnt = kml.newpoint(name=str(label), coords=kml_coords)
            
            elif shp.shapeType in [shapefile.POLYLINE, shapefile.POLYGON]:
                if shp.shapeType == shapefile.POLYGON:
                    if kml_coords[0] != kml_coords[-1]: kml_coords.append(kml_coords[0])
                    poly = kml.newpolygon(name=str(label), outerboundaryis=kml_coords)
                    poly.style.linestyle.color = simplekml.Color.red
                    poly.style.linestyle.width = 2
                    if mode == "Swapped":
                        poly.style.linestyle.color = simplekml.Color.yellow # Yellow for swapped
                    poly.style.polystyle.fill = 0
                    poly.altitudemode = simplekml.AltitudeMode.clamptoground
                else:
                    ln = kml.newlinestring(name=str(label), coords=kml_coords)
                    ln.style.linestyle.color = simplekml.Color.red
                    ln.style.linestyle.width = 2
                    ln.altitudemode = simplekml.AltitudeMode.clamptoground

        # Save File
        out_name = input_path.replace(".shp", f"_{mode}.kml")
        kml.save(out_name)
        print(f"{GREEN}   -> Saved: {out_name}{RESET}")

    print(f"\n{WHITE}Done! Try opening both KML files in Google Earth.{RESET}")

if __name__ == "__main__":
    main()