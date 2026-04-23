import os
import subprocess
import sys
from colorama import init, Fore, Style
from app_config import load_config, setup_logger

init(autoreset=True)
CYAN = Fore.CYAN + Style.BRIGHT; GREEN = Fore.GREEN + Style.BRIGHT
YELLOW = Fore.YELLOW + Style.BRIGHT; RED = Fore.RED + Style.BRIGHT
WHITE = Fore.WHITE + Style.BRIGHT; RESET = Style.RESET_ALL

def main():
    load_config()
    logger = setup_logger("launcher")
    python_exe = sys.executable
    while True:
        os.system('cls' if os.name == 'nt' else 'clear')
        print(f"\n{YELLOW}================================================")
        print(f"{CYAN}       DROID SURVAIR - MASTER SUITE")
        print(f"{YELLOW}================================================{RESET}")
        print(f"{GREEN}   [1] DTM PRO CONVERTER{RESET} (Tiff -> DXF/KML)")
        print(f"{GREEN}   [2] AREA FLIGHT PLANNER{RESET} (Polygon -> Grid)")
        print(f"{GREEN}   [3] LINEAR FLIGHT PLANNER{RESET} (Line -> Corridor)")
        print(f"{GREEN}   [4] SHP TO KML CONVERTER{RESET} (Shapefile -> Google Earth)")
        print(f"   ---------------------------")
        print(f"{RED}   [5] EXIT{RESET}")
        
        choice = input(f"\n{WHITE}   Enter Option (1-5): {RESET}")

        if choice == '1':
            try:
                subprocess.run([python_exe, "dtm_grid_converter.py"], check=False)
            except Exception as exc:
                logger.exception("Failed to launch dtm_grid_converter.py: %s", exc)
                print(f"{RED}[ERROR] Could not start DTM converter. Check process_log.txt{RESET}")
            input(f"\n{CYAN}Press Enter...{RESET}")
        elif choice == '2':
            try:
                subprocess.run([python_exe, "flight_grid_tool.py"], check=False)
            except Exception as exc:
                logger.exception("Failed to launch flight_grid_tool.py: %s", exc)
                print(f"{RED}[ERROR] Could not start area planner. Check process_log.txt{RESET}")
            input(f"\n{CYAN}Press Enter...{RESET}")
        elif choice == '3':
            try:
                subprocess.run([python_exe, "linear_flight_tool.py"], check=False)
            except Exception as exc:
                logger.exception("Failed to launch linear_flight_tool.py: %s", exc)
                print(f"{RED}[ERROR] Could not start linear planner. Check process_log.txt{RESET}")
            input(f"\n{CYAN}Press Enter...{RESET}")
        elif choice == '4':
            try:
                subprocess.run([python_exe, "shp_to_kml.py"], check=False)
            except Exception as exc:
                logger.exception("Failed to launch shp_to_kml.py: %s", exc)
                print(f"{RED}[ERROR] Could not start SHP->KML tool. Check process_log.txt{RESET}")
            input(f"\n{CYAN}Press Enter...{RESET}")
        elif choice == '5':
            break

if __name__ == "__main__":
    main()