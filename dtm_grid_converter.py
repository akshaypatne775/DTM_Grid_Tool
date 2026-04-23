import rasterio
import rasterio.features
from rasterio.windows import Window
import numpy as np
import pandas as pd
import os
import glob
import ezdxf
import math
import simplekml
from shapely.geometry import shape
from shapely.ops import unary_union
from pyproj import Transformer
from colorama import init, Fore, Style
from tqdm import tqdm
from app_config import load_config, setup_logger

init(autoreset=True)
CYAN = Fore.CYAN + Style.BRIGHT; GREEN = Fore.GREEN + Style.BRIGHT
YELLOW = Fore.YELLOW + Style.BRIGHT; RED = Fore.RED + Style.BRIGHT
WHITE = Fore.WHITE + Style.BRIGHT; RESET = Style.RESET_ALL

def main():
    cfg = load_config()
    logger = setup_logger("dtm_grid_converter")
    print(f"\n{YELLOW}--- DTM PRO CONVERTER (Custom Grid) ---{RESET}")
    folder_path = input(f"\n{WHITE}Folder path: {RESET}").strip('"').strip("'")
    if not os.path.exists(folder_path):
        print(f"{RED}[ERROR] Folder not found.{RESET}")
        return

    tif_files = glob.glob(os.path.join(folder_path, "*.tif")) + glob.glob(os.path.join(folder_path, "*.tiff"))
    if not tif_files:
        print(f"{RED}[ERROR] No TIFF found.{RESET}")
        return
    tiff_path = tif_files[0]; base_name = os.path.splitext(os.path.basename(tiff_path))[0]
    print(f"{GREEN}[OK] File: {base_name}{RESET}")

    while True:
        print(f"\n{CYAN}--- EXPORT OPTIONS ---{RESET}")
        print("1. DXF: Heatmap & Text (Pro)")
        print("2. DXF: Simple Points")
        print("3. CSV (AutoCAD)")
        print("4. Generate Boundary (KML/SHP)")
        print("5. Back")
        
        ch = input(f"\n{WHITE}Select: {RESET}")
        
        if ch=='5': break
        
        if ch=='4': 
            generate_boundary(tiff_path, folder_path, base_name)
            continue
            
        # --- NEW: ASK FOR GRID SIZE ---
        if ch in ['1', '2', '3']:
            g_in = input(f"{WHITE}Enter Grid Size in meters [Default {cfg['DEFAULT_GRID_SIZE']}]: {RESET}")
            try:
                grid_size = float(g_in) if g_in.strip() else float(cfg["DEFAULT_GRID_SIZE"])
            except Exception:
                print(f"{RED}Invalid number. Using default grid.{RESET}")
                logger.warning("Invalid grid size input: %s", g_in)
                grid_size = float(cfg["DEFAULT_GRID_SIZE"])
                
            process_grid(tiff_path, folder_path, base_name, ch, grid_size, logger)

def process_grid(path, folder, name, choice, grid, logger):
    print(f"{CYAN}Reading Grid ({grid}m)...{RESET}")
    try:
        pts_arr = read_grid_points_windowed(path, grid, logger)
    except Exception as exc:
        logger.exception("Raster processing failed for %s: %s", path, exc)
        print(f"{RED}[ERROR] Failed to process TIFF. Check process_log.txt{RESET}")
        return

    if pts_arr.size == 0:
        print(f"{RED}[WARN] No valid elevation points found.{RESET}")
        return

    z_vals = pts_arr[:, 2]
    zmin = float(np.min(z_vals))
    zmax = float(np.max(z_vals))
    pts = [tuple(row) for row in pts_arr.tolist()]
    
    name_with_grid = f"{name}_{int(grid)}m"
    
    if choice in ['1','2']: export_dxf(pts, folder, name_with_grid, zmin, zmax, choice=='1')
    if choice=='3': export_csv(pts, folder, name_with_grid)

def read_grid_points_windowed(path, grid, logger, block_size=1024):
    chunks = []
    with rasterio.open(path) as src:
        nd = src.nodata
        xres = abs(src.transform.a)
        yres = abs(src.transform.e)
        step_col = max(1, int(round(grid / xres))) if xres > 0 else 1
        step_row = max(1, int(round(grid / yres))) if yres > 0 else 1

        total_windows = math.ceil(src.width / block_size) * math.ceil(src.height / block_size)
        pbar = tqdm(total=total_windows, desc="Scan", colour="cyan")
        for row_off in range(0, src.height, block_size):
            h = min(block_size, src.height - row_off)
            for col_off in range(0, src.width, block_size):
                w = min(block_size, src.width - col_off)
                window = Window(col_off, row_off, w, h)
                data = src.read(1, window=window)

                rows = np.arange(
                    row_off + ((step_row - (row_off % step_row)) % step_row),
                    row_off + h,
                    step_row,
                    dtype=np.int64,
                )
                cols = np.arange(
                    col_off + ((step_col - (col_off % step_col)) % step_col),
                    col_off + w,
                    step_col,
                    dtype=np.int64,
                )
                if rows.size == 0 or cols.size == 0:
                    pbar.update(1)
                    continue

                rr, cc = np.meshgrid(rows, cols, indexing="ij")
                local_rr = rr - row_off
                local_cc = cc - col_off
                z = data[local_rr, local_cc].astype(np.float32)

                valid_mask = z >= -1000
                if nd is not None:
                    valid_mask &= z != nd

                if np.any(valid_mask):
                    rr_valid = rr[valid_mask]
                    cc_valid = cc[valid_mask]
                    z_valid = z[valid_mask]
                    xs, ys = rasterio.transform.xy(src.transform, rr_valid, cc_valid, offset="center")
                    chunk = np.column_stack(
                        (
                            np.asarray(xs, dtype=np.float64),
                            np.asarray(ys, dtype=np.float64),
                            z_valid.astype(np.float64),
                        )
                    )
                    chunks.append(chunk)
                pbar.update(1)
        pbar.close()

    if not chunks:
        logger.warning("No valid raster points extracted from %s", path)
        return np.empty((0, 3), dtype=np.float64)
    return np.vstack(chunks)

def export_dxf(pts, f, n, zmin, zmax, pro):
    print(f"{YELLOW}Writing DXF...{RESET}"); doc=ezdxf.new('R2010'); msp=doc.modelspace()
    doc.layers.new('DTM_POINTS', dxfattribs={'color':2}); doc.layers.new('DTM_TEXT', dxfattribs={'color':7})
    zr = zmax-zmin if zmax!=zmin else 1; cnt=0
    for x,y,z in tqdm(pts, desc="Draw", colour='green'):
        c=2
        if pro:
            r=(z-zmin)/zr
            c = 5 if r<.2 else 4 if r<.4 else 3 if r<.6 else 2 if r<.8 else 1
        msp.add_point((x,y,z), dxfattribs={'layer':'DTM_POINTS', 'color':c})
        # Text density thoda adjust kiya grid ke hisaab se
        if pro and cnt%4==0: msp.add_text(f"{z:.1f}", dxfattribs={'layer':'DTM_TEXT', 'height':.6}).set_placement((x+.4,y+.4))
        cnt+=1
    doc.saveas(os.path.join(f, f"{n}_{'Pro' if pro else 'Simple'}.dxf")); print(f"{GREEN}Done.{RESET}")

def export_csv(pts, f, n):
    print(f"{YELLOW}Saving CSV...{RESET}"); df=pd.DataFrame(pts, columns=['E','N','Z'])
    chnk=500000; prts=math.ceil(len(df)/chnk)
    for i in range(prts): df.iloc[i*chnk:(i+1)*chnk].to_csv(os.path.join(f,f"{n}_P{i+1}.csv"), index=False, header=False)
    print(f"{GREEN}Done.{RESET}")

def generate_boundary(path, f, n):
    print(f"{YELLOW}Tracing Boundary...{RESET}")
    with rasterio.open(path) as src:
        m=src.dataset_mask(); s=rasterio.features.shapes(m, transform=src.transform)
        polys=[shape(g) for g,v in s if v!=0]; bound=unary_union(polys).simplify(1.0)
        doc=ezdxf.new('R2010'); msp=doc.modelspace(); doc.layers.new('BOUND',dxfattribs={'color':1})
        p_list = [bound] if bound.geom_type=='Polygon' else bound.geoms
        for p in p_list: msp.add_lwpolyline(p.exterior.coords, dxfattribs={'layer':'BOUND', 'closed':True})
        doc.saveas(os.path.join(f, f"{n}_Bound.dxf"))
        if src.crs:
            tf=Transformer.from_crs(src.crs, "epsg:4326", always_xy=True); kml=simplekml.Kml()
            for p in p_list: 
                coords=[tf.transform(x,y) for x,y in p.exterior.coords]
                kml.newpolygon(name="B", outerboundaryis=coords).style.linestyle.color=simplekml.Color.red
            kml.save(os.path.join(f, f"{n}_Bound.kml"))
            print(f"{GREEN}KML & DXF Saved.{RESET}")
        else: print(f"{RED}No CRS for KML.{RESET}")

if __name__=="__main__": main()