import os
import zipfile
import simplekml
import requests
import numpy as np
import math
from concurrent.futures import ThreadPoolExecutor, as_completed
from shapely.geometry import LineString, Point
from shapely.ops import substring
from pyproj import Transformer, CRS
from xml.etree import ElementTree as ET
from colorama import init, Fore, Style
from tqdm import tqdm
import glob
from app_config import load_config, setup_logger

init(autoreset=True)
CYAN = Fore.CYAN + Style.BRIGHT; GREEN = Fore.GREEN + Style.BRIGHT
YELLOW = Fore.YELLOW + Style.BRIGHT; RED = Fore.RED + Style.BRIGHT
WHITE = Fore.WHITE + Style.BRIGHT; RESET = Style.RESET_ALL

def main():
    cfg = load_config()
    logger = setup_logger("linear_flight_tool")
    print(f"\n{YELLOW}======================================================{RESET}")
    print(f"{CYAN}   LINEAR MISSION PLANNER (Auto Road Scanner){RESET}")
    print(f"{YELLOW}======================================================{RESET}")
    print(f"{WHITE}   Scanning flight path to find the BEST road access point...{RESET}")
    
    # 1. Input Logic
    user_input = input(f"\n{WHITE}Center Line KML/KMZ Path: {RESET}").strip('"').strip("'")
    
    input_path = user_input
    if os.path.isdir(user_input):
        files = glob.glob(os.path.join(user_input, "*.kml")) + glob.glob(os.path.join(user_input, "*.kmz"))
        if files: input_path = files[0]
        else: print(f"{RED}[ERROR] No KML found.{RESET}"); return
    elif not os.path.exists(user_input): print(f"{RED}[ERROR] File not found.{RESET}"); return

    # 2. Read Center Line
    coords_latlon = read_kml_line(input_path)
    if not coords_latlon or len(coords_latlon) < 2:
        print(f"{RED}[ERROR] Valid LineString not found.{RESET}"); return

    # 3. Projection Setup
    start_pt = coords_latlon[0]
    zone = int((start_pt[0] + 180) / 6) + 1
    hemi = 'north' if start_pt[1] >= 0 else 'south'
    
    crs_wgs = CRS.from_string("epsg:4326")
    crs_utm = CRS.from_string(f"+proj=utm +zone={zone} +{hemi} +datum=WGS84 +units=m +no_defs")
    
    to_m = Transformer.from_crs(crs_wgs, crs_utm, always_xy=True).transform
    to_ll = Transformer.from_crs(crs_utm, crs_wgs, always_xy=True).transform
    
    line_m = LineString([to_m(x, y) for x, y in coords_latlon])
    line_m = line_m.simplify(1.0, preserve_topology=True)
    
    print(f"{GREEN}   -> Total Length: {line_m.length/1000:.2f} km{RESET}")

    # 4. Settings
    OFFSET_DIST = float(cfg["OFFSET_DIST"])
    EXTENSION_DIST = float(cfg["EXTENSION_DIST"])
    LINEAR_OVERLAP = 50   
    
    # 5. Processing Loop
    print(f"\n{CYAN}[STEP 2] Optimizing Flight Paths...{RESET}")
    
    segments = []
    current_dist = 0
    seg_id = 1
    
    pbar = tqdm(total=int(line_m.length), desc="Processing", colour='yellow')
    
    while current_dist < line_m.length:
        proposed_len = 5000 # Default 5km
        
        # Terrain Check
        check_end_dist = min(current_dist + 5000, line_m.length)
        p1 = line_m.interpolate(current_dist)
        p2 = line_m.interpolate((current_dist + check_end_dist)/2)
        p3 = line_m.interpolate(check_end_dist)
        
        samples_ll = [to_ll(p.x, p.y) for p in [p1, p2, p3]]
        terrain = "FLAT"
        try:
            elevs = get_elevation_batch(samples_ll, cfg, logger)
            if elevs and (max(elevs) - min(elevs)) > 120:
                terrain = "HILLY"
                proposed_len = 3000
        except Exception as exc:
            logger.warning("Elevation check failed on segment %s: %s", seg_id, exc)
            print(f"{YELLOW}[WARN] Elevation API failed, using FLAT terrain for segment {seg_id}.{RESET}")
            
        end_dist = min(current_dist + proposed_len, line_m.length)
        
        # Geometry Generation
        center_seg = substring(line_m, current_dist, end_dist)
        extended_center = extend_linestring(center_seg, EXTENSION_DIST)
        
        try:
            # Generate Parallel Lines
            left_line = robust_offset(extended_center, OFFSET_DIST, 'left')
            right_line = robust_offset(extended_center, OFFSET_DIST, 'right')
            
            # Force Forward Direction
            ref_start = Point(extended_center.coords[0])
            
            l_coords = list(left_line.coords)
            if Point(l_coords[0]).distance(ref_start) > Point(l_coords[-1]).distance(ref_start):
                l_coords.reverse()
                left_line = LineString(l_coords)
            
            r_coords = list(right_line.coords)
            if Point(r_coords[0]).distance(ref_start) > Point(r_coords[-1]).distance(ref_start):
                r_coords.reverse()
                right_line = LineString(r_coords)
            
            # --- INTELLIGENT ACCESS POINT SCANNER ---
            # Instead of guessing, we check 5 points along the LEFT line
            # 0% (Start), 25%, 50% (Mid), 75%, 100% (End)
            
            check_fractions = [0.0, 0.25, 0.5, 0.75, 1.0]
            best_candidate = None
            min_dist_to_road = float('inf')
            
            for frac in check_fractions:
                # Calculate point on line
                dist_on_line = left_line.length * frac
                pt_m = left_line.interpolate(dist_on_line)
                pt_ll = to_ll(pt_m.x, pt_m.y)
                
                # Check OSM distance
                road_dist = get_distance_to_nearest_road(pt_ll[1], pt_ll[0], cfg, logger)
                
                # If road is closer than previous best, pick this spot
                if road_dist < min_dist_to_road:
                    min_dist_to_road = road_dist
                    best_candidate = {
                        'pt_m': pt_m,
                        'dist_on_line': dist_on_line,
                        'label': f"Loc: {int(frac*100)}%"
                    }
            
            # If API fails or no road found nearby (<2km), default to Start (0.0)
            if min_dist_to_road > 2000:
                best_candidate = {'pt_m': Point(l_coords[0]), 'dist_on_line': 0, 'label': "Default Start"}
            
            # Set Home Location
            home_pt_m = best_candidate['pt_m']
            split_dist = best_candidate['dist_on_line']
            
            # --- RE-ROUTE PATH BASED ON BEST POINT ---
            path_coords = []
            
            # Split Left Line at Home Point
            # If split is at 0 (Start) or Length (End), handle simply
            
            l1_coords = [] # Start -> Home
            l2_coords = [] # Home -> End
            
            if split_dist < 1.0: # Starts at beginning
                l2_coords = l_coords
            elif split_dist > left_line.length - 1.0: # Starts at end
                l1_coords = l_coords
            else:
                left_part_1 = substring(left_line, 0, split_dist)
                left_part_2 = substring(left_line, split_dist, left_line.length)
                l1_coords = list(left_part_1.coords)
                l2_coords = list(left_part_2.coords)
            
            # 1. Start at Home (On Left Line)
            # 2. Fly to Left End
            if l2_coords: path_coords.extend(l2_coords)
            
            # 3. Connect to Right End & Fly Backwards to Right Start
            path_coords.extend(r_coords[::-1])
            
            # 4. Connect to Left Start & Fly to Home
            if l1_coords: path_coords.extend(l1_coords)
            
            # 5. Close Loop (Land at Home)
            path_coords.append((home_pt_m.x, home_pt_m.y))
            
            flight_track = LineString(path_coords)
            home_pt_ll = to_ll(home_pt_m.x, home_pt_m.y)
            
        except Exception as e:
            logger.exception("Segment %s geometry generation failed: %s", seg_id, e)
            flight_track = extended_center
            home_pt_ll = (0,0)
            best_candidate = {'label': 'Error'}
            min_dist_to_road = 0
            print(f"{RED}Seg {seg_id} Error: {e}{RESET}")

        segments.append({
            "id": seg_id,
            "type": terrain,
            "center": center_seg,
            "track": flight_track,
            "home": home_pt_ll,
            "access_info": f"{best_candidate['label']} ({int(min_dist_to_road)}m to road)"
        })
        
        step = end_dist - current_dist
        pbar.update(int(step))
        if end_dist >= line_m.length: break
        
        current_dist = end_dist - LINEAR_OVERLAP 
        seg_id += 1

    pbar.close()
    
    # 6. Save KML
    print(f"\n{CYAN}[STEP 3] Saving KML...{RESET}")
    kml = simplekml.Kml()
    kml.document.name = "Flight Tracks (Auto-Road Access)"

    for seg in segments:
        fld = kml.newfolder(name=f"Segment {seg['id']} ({seg['type']})")
        
        # Center Line
        c_coords = [to_ll(x, y) for x, y in seg['center'].coords]
        ln = fld.newlinestring(name="Center Axis", coords=c_coords)
        ln.style.linestyle.color = simplekml.Color.green if seg['type'] == "FLAT" else simplekml.Color.red
        ln.style.linestyle.width = 2
        
        # Flight Path
        t_coords = [to_ll(x, y) for x, y in seg['track'].coords]
        tr = fld.newlinestring(name="Drone Path", coords=t_coords)
        tr.style.linestyle.color = simplekml.Color.white
        tr.style.linestyle.width = 3
        
        # Home Point Marker (ON THE LINE)
        pnt = fld.newpoint(name="Takeoff Point", coords=[seg['home']])
        pnt.description = seg['access_info']
        pnt.style.iconstyle.icon.href = 'http://maps.google.com/mapfiles/kml/shapes/cabs.png' # Car Icon
        pnt.style.iconstyle.scale = 1.0

    folder = os.path.dirname(input_path)
    fname = os.path.splitext(os.path.basename(input_path))[0]
    out_file = os.path.join(folder, f"{fname}_AutoRoadAccess.kml")
    
    kml.save(out_file)
    print(f"{GREEN}[SUCCESS] Saved: {out_file}{RESET}")
    print(f"{WHITE}Takeoff is placed at the NEAREST road point along the flight path.{RESET}")

# --- OSM DISTANCE FINDER ---
def get_distance_to_nearest_road(lat, lon, cfg, logger):
    """
    Returns distance in meters to nearest road using Overpass API.
    """
    overpass_url = cfg["OVERPASS_API_URL"]
    radius = 2000 # Search radius
    query = f"""
    [out:json];
    way["highway"~"motorway|trunk|primary|secondary|tertiary|unclassified|residential|service|track"](around:{radius},{lat},{lon});
    (._;>;);
    out body;
    """
    try:
        r = requests.get(overpass_url, params={'data': query}, timeout=5)
        if r.status_code == 200:
            data = r.json()
            if not data['elements']: return 9999
            
            min_dist = 9999
            for el in data['elements']:
                if el['type'] == 'node':
                    # Approx dist in meters
                    d = math.sqrt((el['lat']-lat)**2 + (el['lon']-lon)**2) * 111000
                    if d < min_dist: min_dist = d
            return min_dist
        logger.warning("Overpass API non-200 status: %s", r.status_code)
    except requests.RequestException as exc:
        logger.warning("Overpass API request failed: %s", exc)
        print(f"{YELLOW}[WARN] Road lookup timeout/unavailable. Using default access point.{RESET}")
    except Exception as exc:
        logger.warning("Overpass API parse failed: %s", exc)
    return 9999

# --- HELPERS ---
def robust_offset(line, distance, side):
    offset = line.parallel_offset(distance, side, join_style=2, resolution=16)
    if offset.geom_type == 'MultiLineString':
        return max(offset.geoms, key=lambda x: x.length)
    return offset

def extend_linestring(line, distance):
    coords = list(line.coords)
    p1, p2 = np.array(coords[0]), np.array(coords[1])
    vec = p1 - p2; len_v = np.linalg.norm(vec)
    if len_v > 0: coords.insert(0, tuple(p1 + (vec/len_v)*distance))
    p_last, p_prev = np.array(coords[-1]), np.array(coords[-2])
    vec = p_last - p_prev; len_v = np.linalg.norm(vec)
    if len_v > 0: coords.append(tuple(p_last + (vec/len_v)*distance))
    return LineString(coords)

def read_kml_line(path):
    try:
        tree = None
        if path.lower().endswith('.kmz'):
            with zipfile.ZipFile(path, 'r') as z:
                kml_f = [f for f in z.namelist() if f.lower().endswith('.kml')]
                if kml_f:
                    with z.open(kml_f[0]) as f: tree = ET.parse(f)
        else: tree = ET.parse(path)
        if tree is None: return None
        root = tree.getroot()
        for elem in root.iter():
            if 'LineString' in elem.tag:
                for child in elem.iter():
                    if 'coordinates' in child.tag.lower():
                        text = child.text.strip(); coords = []
                        for pair in text.split():
                            try:
                                p = pair.split(',')
                                coords.append((float(p[0]), float(p[1])))
                            except (ValueError, IndexError):
                                continue
                        if len(coords) > 1: return coords
    except Exception:
        return None
    return None

def get_elevation_batch(coords, cfg, logger):
    if not coords:
        return None

    elevations = [None] * len(coords)
    max_workers = min(8, len(coords))
    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        future_map = {
            pool.submit(fetch_single_elevation, lon, lat, cfg["OPEN_ELEVATION_API_URL"]): idx
            for idx, (lon, lat) in enumerate(coords)
        }
        for future in as_completed(future_map):
            idx = future_map[future]
            try:
                elevations[idx] = future.result()
            except requests.RequestException as exc:
                logger.warning("Open-Elevation request failed: %s", exc)
            except Exception as exc:
                logger.warning("Open-Elevation parsing failed: %s", exc)

    valid = [e for e in elevations if e is not None]
    if not valid:
        print(f"{YELLOW}[WARN] Elevation service unavailable. Falling back to FLAT terrain.{RESET}")
        logger.warning("All Open-Elevation requests failed; fallback to FLAT terrain.")
        return None
    return valid

def fetch_single_elevation(lon, lat, api_url):
    payload = {"locations": [{"latitude": lat, "longitude": lon}]}
    response = requests.post(api_url, json=payload, timeout=3)
    response.raise_for_status()
    data = response.json()
    results = data.get("results", [])
    if not results:
        return None
    return results[0].get("elevation")

if __name__ == "__main__":
    main()