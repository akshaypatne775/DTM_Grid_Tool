import os
import zipfile
import simplekml
import numpy as np
from shapely.geometry import Polygon, box
from shapely.ops import unary_union
from pyproj import Transformer, CRS
from xml.etree import ElementTree as ET
from colorama import init, Fore, Style
from tqdm import tqdm
import glob
import math
from app_config import load_config, setup_logger

try:
    import geopandas as gpd
except Exception:
    gpd = None

init(autoreset=True)
CYAN = Fore.CYAN + Style.BRIGHT; GREEN = Fore.GREEN + Style.BRIGHT
YELLOW = Fore.YELLOW + Style.BRIGHT; RED = Fore.RED + Style.BRIGHT
WHITE = Fore.WHITE + Style.BRIGHT; RESET = Style.RESET_ALL

def main():
    cfg = load_config()
    logger = setup_logger("flight_grid_tool")
    print(f"\n{YELLOW}======================================================{RESET}")
    print(f"{CYAN}   FLIGHT PLANNER PRO (Balanced Merging){RESET}")
    print(f"{YELLOW}======================================================{RESET}")
    
    # 1. Input Path
    user_input = input(f"\n{WHITE}Path (KML/KMZ or Folder): {RESET}").strip('"').strip("'")
    
    input_path = user_input
    if os.path.isdir(user_input):
        print(f"{YELLOW}   [INFO] Folder detected. Searching...{RESET}")
        files = glob.glob(os.path.join(user_input, "*.kml")) + glob.glob(os.path.join(user_input, "*.kmz"))
        if files:
            input_path = files[0]
            print(f"{GREEN}   [FOUND] {os.path.basename(input_path)}{RESET}")
        else:
            print(f"{RED}[ERROR] No KML/KMZ found.{RESET}"); return
    elif not os.path.exists(user_input):
        print(f"{RED}[ERROR] Path not found.{RESET}"); return

    # 2. Custom Area Input
    try:
        area_str = input(f"\n{WHITE}Enter Target Block Area (sq km) [Default {cfg['TARGET_AREA_SQKM']}]: {RESET}")
        TARGET_AREA_SQKM = float(area_str) if area_str.strip() else float(cfg["TARGET_AREA_SQKM"])
        
        target_area_sqm = TARGET_AREA_SQKM * 1000000
        GRID_SIZE = math.sqrt(target_area_sqm)
        
        # Merge Threshold: Blocks smaller than 50% will be merged
        MIN_AREA_THRESHOLD = target_area_sqm * 0.50 
        
        print(f"{CYAN}   -> Grid Size: {GRID_SIZE:.0f}m x {GRID_SIZE:.0f}m{RESET}")
        print(f"{CYAN}   -> Small Blocks (< {MIN_AREA_THRESHOLD/10000:.1f} ha) will be merged.{RESET}")
        
    except ValueError:
        print(f"{RED}[ERROR] Invalid Number. Using default.{RESET}")
        logger.warning("Invalid target area input: %s", area_str)
        TARGET_AREA_SQKM = float(cfg["TARGET_AREA_SQKM"])
        target_area_sqm = TARGET_AREA_SQKM * 1000000
        GRID_SIZE = math.sqrt(target_area_sqm)
        MIN_AREA_THRESHOLD = target_area_sqm * 0.50

    # 3. Read Boundary
    print(f"\n{CYAN}[STEP 1] Reading & Projecting Boundary...{RESET}")
    base_poly_latlon = read_boundary_latlon(input_path, logger)
    if base_poly_latlon is None:
        print(f"{RED}[ERROR] Geometry not found.{RESET}"); return

    # Projection
    try:
        c = base_poly_latlon.centroid
        zone = int((c.x + 180) / 6) + 1
        hemi = 'north' if c.y >= 0 else 'south'
        
        crs_wgs = CRS.from_string("epsg:4326")
        crs_utm = CRS.from_string(f"+proj=utm +zone={zone} +{hemi} +datum=WGS84 +units=m +no_defs")
        
        to_m = Transformer.from_crs(crs_wgs, crs_utm, always_xy=True).transform
        to_ll = Transformer.from_crs(crs_utm, crs_wgs, always_xy=True).transform
        
        original_poly_m = transform_polygon(base_poly_latlon, to_m)
        
        # --- Safety Buffer Limit ---
        safety_buffer_m = float(cfg["SAFETY_BUFFER_M"])
        limit_poly_m = original_poly_m.buffer(safety_buffer_m, join_style=2)
        print(f"{GREEN}   -> Survey Area (with {int(safety_buffer_m)}m buffer): {limit_poly_m.area/1e6:.2f} sq km{RESET}")

        # 4. Raw Grid Generation
        print(f"\n{CYAN}[STEP 2] Generating Raw Grid...{RESET}")
        
        minx, miny, maxx, maxy = limit_poly_m.bounds
        x_ranges = np.arange(minx, maxx, GRID_SIZE)
        y_ranges = np.arange(miny, maxy, GRID_SIZE)
        
        raw_blocks = []
        
        for x in x_ranges:
            for y in y_ranges:
                cell = box(x, y, x + GRID_SIZE, y + GRID_SIZE)
                if cell.intersects(limit_poly_m):
                    clipped_shape = cell.intersection(limit_poly_m)
                    
                    if clipped_shape.area > 1000:
                        if clipped_shape.geom_type == 'Polygon':
                            raw_blocks.append(clipped_shape)
                        elif clipped_shape.geom_type == 'MultiPolygon':
                            for p in clipped_shape.geoms:
                                if p.area > 1000: raw_blocks.append(p)

        print(f"{YELLOW}   -> Initial Blocks: {len(raw_blocks)}{RESET}")

        # 5. BALANCED MERGE LOGIC (The Fix)
        print(f"\n{CYAN}[STEP 3] Balancing Small Blocks...{RESET}")
        
        merged_blocks = raw_blocks[:]
        changes_made = True
        
        while changes_made:
            changes_made = False
            # Sort by area (smallest first)
            merged_blocks.sort(key=lambda p: p.area)
            
            skip_indices = set()
            
            for i, poly in enumerate(merged_blocks):
                if i in skip_indices: continue
                
                # Check if block is small
                if poly.area < MIN_AREA_THRESHOLD:
                    
                    # Find VALID neighbors
                    candidates = []
                    for j, neighbor in enumerate(merged_blocks):
                        if i == j or j in skip_indices: continue
                        
                        if poly.touches(neighbor) or poly.intersects(neighbor):
                            # Ensure they actually share a border
                            inter = poly.intersection(neighbor)
                            # Logic for LineString intersection length
                            shared_len = inter.length if not inter.is_empty else 0
                            
                            if shared_len > 10: # Must share at least 10m border
                                candidates.append((j, neighbor, shared_len))
                    
                    if candidates:
                        # --- SELECTION STRATEGY: PICK SMALLEST NEIGHBOR ---
                        # Instead of longest border, pick the neighbor with smallest Area
                        # This prevents adding to an already huge 80ha block if a 20ha neighbor exists.
                        
                        # Sort candidates by Area (Ascending)
                        candidates.sort(key=lambda c: c[1].area)
                        
                        best_neighbor_idx = candidates[0][0]
                        neighbor = candidates[0][1]
                        
                        # Merge
                        try:
                            merged_poly = unary_union([poly, neighbor])
                            merged_poly = merged_poly.simplify(0.1, preserve_topology=True)
                            
                            # Update neighbor
                            merged_blocks[best_neighbor_idx] = merged_poly
                            
                            # Remove current small block
                            skip_indices.add(i)
                            changes_made = True
                        except Exception as exc:
                            logger.warning("Merge skipped due to geometry error: %s", exc)
            
            # Rebuild list
            merged_blocks = [p for i, p in enumerate(merged_blocks) if i not in skip_indices]

        print(f"{GREEN}   -> Optimized to {len(merged_blocks)} Flight Blocks.{RESET}")

        # 6. Apply Overlap & Final Save
        print(f"\n{CYAN}[STEP 4] Applying overlap & Saving...{RESET}")
        
        flight_blocks_final = []
        internal_overlap = float(cfg["INTERNAL_OVERLAP_M"])
        
        for poly in tqdm(merged_blocks, desc="Finalizing", colour='green'):
            buffered = poly.buffer(internal_overlap, join_style=2)
            final = buffered.intersection(limit_poly_m)
            flight_blocks_final.append(final)

        # Save KML
        kml = simplekml.Kml()
        kml.document.name = f"Flight Grid ({TARGET_AREA_SQKM} sqkm Balanced)"

        # Blue Line
        orig_ll = transform_polygon(original_poly_m, to_ll)
        orig_parts = [orig_ll] if orig_ll.geom_type == 'Polygon' else orig_ll.geoms
        for part in orig_parts:
            pol = kml.newpolygon(name="Original Boundary")
            pol.outerboundaryis = list(part.exterior.coords)
            pol.style.linestyle.color = simplekml.Color.blue
            pol.style.linestyle.width = 3
            pol.style.polystyle.fill = 0 

        # Alternating styled blocks + centroid pins
        fill_colors = [
            simplekml.Color.changealphaint(50, simplekml.Color.red),
            simplekml.Color.changealphaint(50, simplekml.Color.yellow),
        ]
        for i, poly in enumerate(flight_blocks_final):
            poly_ll = transform_polygon(poly, to_ll)
            area_ha = poly.area / 10000
            block_name = f"F{i+1}"
            
            polys_draw = [poly_ll] if poly_ll.geom_type == 'Polygon' else poly_ll.geoms
            for p_part in polys_draw:
                name_label = f"{block_name} ({area_ha:.1f} ha)"
                kml_poly = kml.newpolygon(name=name_label, outerboundaryis=list(p_part.exterior.coords))
                kml_poly.style.linestyle.color = simplekml.Color.red
                kml_poly.style.linestyle.width = 2
                kml_poly.style.polystyle.color = fill_colors[i % len(fill_colors)]

            centroid = poly_ll.centroid
            pin = kml.newpoint(name=block_name, coords=[(centroid.x, centroid.y)])
            pin.description = name_label
            pin.style.labelstyle.scale = 1.0
            pin.style.iconstyle.icon.href = "http://maps.google.com/mapfiles/kml/paddle/red-circle.png"

        folder = os.path.dirname(input_path)
        fname = os.path.splitext(os.path.basename(input_path))[0]
        out_file = os.path.join(folder, f"{fname}_BalancedGrid.kml")
        
        kml.save(out_file)
        print(f"{GREEN}[SUCCESS] File Saved: {out_file}{RESET}")

    except Exception as e:
        logger.exception("Flight grid generation crashed: %s", e)
        print(f"{RED}[CRASH] Error: {e}{RESET}")

# --- HELPERS ---
def read_boundary_latlon(filepath, logger):
    if gpd is not None:
        try:
            if filepath.lower().endswith(".kmz"):
                # KMZ fallback still uses parser below.
                raise ValueError("KMZ read via geopandas may fail; using parser fallback.")
            gdf = gpd.read_file(filepath)
            if gdf.empty:
                return None
            gdf = gdf[gdf.geometry.notnull()]
            if gdf.empty:
                return None
            if gdf.crs is None:
                logger.warning("Input boundary has no CRS; assuming EPSG:4326.")
                gdf = gdf.set_crs(epsg=4326, allow_override=True)
            elif gdf.crs.to_epsg() != 4326:
                logger.info("Reprojecting boundary from %s to EPSG:4326", gdf.crs)
                gdf = gdf.to_crs(epsg=4326)
            geom = gdf.unary_union
            if geom.geom_type == "MultiPolygon":
                return max(geom.geoms, key=lambda p: p.area)
            if geom.geom_type == "Polygon":
                return geom
        except Exception as exc:
            logger.warning("GeoPandas boundary read failed, fallback to XML parser: %s", exc)
    return read_kml_or_kmz(filepath, logger)

def read_kml_or_kmz(filepath, logger):
    try:
        tree = None
        if filepath.lower().endswith('.kmz'):
            with zipfile.ZipFile(filepath, 'r') as z:
                kml_files = [f for f in z.namelist() if f.lower().endswith('.kml')]
                if kml_files:
                    with z.open(kml_files[0]) as f: tree = ET.parse(f)
        else: tree = ET.parse(filepath)
        if tree is None: return None
        root = tree.getroot(); polygons = []
        for elem in root.iter():
            if 'coordinates' in elem.tag.lower():
                text = elem.text.strip(); points = []
                for pair in text.split():
                    try:
                        points.append((float(pair.split(',')[0]), float(pair.split(',')[1])))
                    except (ValueError, IndexError):
                        continue
                if len(points) > 2:
                    if points[0] != points[-1]: points.append(points[0])
                    poly = Polygon(points)
                    if poly.is_valid: polygons.append(poly)
        return max(polygons, key=lambda p: p.area) if polygons else None
    except Exception as exc:
        logger.exception("Boundary parse failed: %s", exc)
        return None

def transform_polygon(polygon, func):
    if polygon.geom_type == 'Polygon':
        return Polygon([func(x, y) for x, y in polygon.exterior.coords])
    elif polygon.geom_type == 'MultiPolygon':
        largest = max(polygon.geoms, key=lambda p: p.area)
        return Polygon([func(x, y) for x, y in largest.exterior.coords])
    return polygon

if __name__ == "__main__":
    main()