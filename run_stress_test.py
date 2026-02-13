import subprocess
import time
import os
import sys

def run_test(iteration, width, height):
    print(f"[{iteration}] Testing {width}x{height} map...", end="", flush=True)
    
    cmd = ["tracking_planner.exe", str(width), str(height)]
    
    start_time = time.time()
    try:
        # Run with timeout to catch freezes
        result = subprocess.run(
            cmd, 
            capture_output=True, 
            text=True, 
            timeout=15,
            cwd=os.getcwd()
        )
        duration = time.time() - start_time
        
        output = result.stdout
        
        if "Reached target!" in output:
            print(f" PASS ({duration:.2f}s)")
            return True, output
        elif "Max steps reached" in output:
            print(f" FAIL (Max steps) ({duration:.2f}s)")
            return False, output
        elif "Failed to find valid start pos" in output:
            print(f" SKIP (Init failed) ({duration:.2f}s)")
            return None, output
        else:
            print(f" FAIL (Unknown error) return={result.returncode} ({duration:.2f}s)")
            return False, output
            
    except subprocess.TimeoutExpired:
        print(" FAIL (Timeout)")
        return False, "Timeout"
    except Exception as e:
        print(f" ERROR ({e})")
        return False, str(e)

def main():
    total_tests = 50
    passed = 0
    failed = 0
    skipped = 0
    
    log_dir = "test_logs"
    if not os.path.exists(log_dir):
        os.makedirs(log_dir)
        
    print(f"Starting stress test with {total_tests} iterations...")
    
    for i in range(1, total_tests + 1):
        # Randomize size slightly or keep fixed? 
        # User said "arbitrary map", let's vary size slightly or keep it challenging
        width = 100
        height = 100
        
        success, output = run_test(i, width, height)
        
        if success:
            passed += 1
        elif success is False:
            failed += 1
            # Save log for failed test
            with open(f"{log_dir}/fail_{i}.log", "w") as f:
                f.write(output)
        else:
            skipped += 1

    print("\n" + "="*30)
    print("Test Summary")
    print("="*30)
    print(f"Total:   {total_tests}")
    print(f"Passed:  {passed}")
    print(f"Failed:  {failed}")
    print(f"Skipped: {skipped}")
    
    if total_tests > 0:
        pass_rate = passed / (total_tests - skipped) * 100 if (total_tests - skipped) > 0 else 0
        print(f"Success Rate (excluding skips): {pass_rate:.1f}%")

if __name__ == "__main__":
    main()
