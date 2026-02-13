import subprocess
import time
import os
import random

EXE_PATH = "tracking_planner.exe"
MAP_DIR = "maps_test"

if not os.path.exists(MAP_DIR):
    os.makedirs(MAP_DIR)

def generate_map_file(filename, width, height, type="random", density=0.15):
    filepath = os.path.join(MAP_DIR, filename)
    with open(filepath, "w") as f:
        if type == "random":
            for _ in range(height):
                line = ""
                for _ in range(width):
                    if random.random() < density:
                        line += "#"
                    else:
                        line += "."
                f.write(line + "\n")
        elif type == "empty":
            for _ in range(height):
                f.write("." * width + "\n")
        elif type == "wall_split":
            # Horizontal wall in the middle
            mid = height // 2
            for r in range(height):
                if r == mid:
                    f.write("#" * width + "\n")
                else:
                    f.write("." * width + "\n")
        elif type == "narrow":
            # Narrow corridor in middle row, surrounded by walls
            for r in range(height):
                if r == height // 2:
                    f.write("." * width + "\n")
                else:
                    f.write("#" * width + "\n")
        elif type == "isolated_rooms":
            # Two 5x5 rooms at top-left and bottom-right, rest walls
            for r in range(height):
                line = ""
                for c in range(width):
                    # Top-left room (0-4, 0-4)
                    if r < 5 and c < 5:
                        line += "."
                    # Bottom-right room (H-5..H-1, W-5..W-1)
                    elif r >= height - 5 and c >= width - 5:
                        line += "."
                    else:
                        line += "#"
                f.write(line + "\n")
                    
    return filepath

def run_test(name, width, height, map_type, density=0.15, timeout=10):
    print(f"Test Case: {name} ({width}x{height}, {map_type})... ", end="", flush=True)
    
    map_file = f"{name}.txt"
    full_map_path = generate_map_file(map_file, width, height, map_type, density)
    
    cmd = [EXE_PATH, str(width), str(height), full_map_path]
    
    start_time = time.time()
    try:
        result = subprocess.run(
            cmd, 
            capture_output=True, 
            text=True, 
            timeout=timeout,
            cwd=os.getcwd()
        )
        duration = time.time() - start_time
        output = result.stdout
        
        # Check return code
        if result.returncode != 0:
            print(f"CRASH (Return Code {result.returncode})")
            return "CRASH", output

        # Check output messages
        if "Reached target!" in output:
            print(f"PASS (Success) [{duration:.2f}s]")
            return "SUCCESS", output
        elif "Max steps reached" in output:
            print(f"PASS (Max Steps) [{duration:.2f}s]")
            return "MAX_STEPS", output
        elif "No path found" in output:
            print(f"PASS (Handled No Path) [{duration:.2f}s]")
            return "NO_PATH", output
        elif "Failed to find valid start pos" in output:
            print(f"SKIP (Init Failed) [{duration:.2f}s]")
            return "SKIP", output
        else:
            print(f"FAIL (Unknown Output) [{duration:.2f}s]")
            return "FAIL", output

    except subprocess.TimeoutExpired:
        print(f"FAIL (Timeout > {timeout}s)")
        return "TIMEOUT", "Timeout"
    except Exception as e:
        print(f"ERROR ({e})")
        return "ERROR", str(e)

def main():
    results = []
    
    # 1. Empty Map
    results.append(run_test("empty_20x20", 20, 20, "empty"))
    
    # 2. Dense Map (High chance of blocking)
    results.append(run_test("dense_30x30", 30, 30, "random", density=0.4))
    
    # 3. Split Map (Disconnected)
    # Run multiple times to catch the case where start/goal are separated
    print("\nRunning Split Map tests (expecting some NO_PATH)...")
    for i in range(5):
        results.append(run_test(f"split_20x20_{i}", 20, 20, "wall_split"))

    # 4. Narrow Corridor (Should succeed if start/goal valid)
    results.append(run_test("narrow_20x20", 20, 20, "narrow"))

    # 5. Isolated Rooms (Should fail with NO_PATH)
    # The map has two 5x5 rooms. Max internal distance is ~8 (Manhattan).
    # main.cpp requires distance >= 20.
    # So start/goal MUST be in different rooms.
    # And there is no path between them.
    results.append(run_test("isolated_20x20", 20, 20, "isolated_rooms"))

    # 6. Large Map Performance
    results.append(run_test("large_100x100", 100, 100, "random", density=0.1, timeout=20))
    
    # 6. Very Large Map
    results.append(run_test("huge_200x200", 200, 200, "random", density=0.1, timeout=30))

    print("\n" + "="*30)
    print("Summary")
    print("="*30)
    for res in results:
        pass # results aggregation if needed

if __name__ == "__main__":
    main()
