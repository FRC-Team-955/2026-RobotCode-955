from os import listdir
from os.path import abspath, dirname

total_play_time = 0

logs = []
dir = dirname(abspath(__file__))
for file in listdir(dir):
    if file.endswith("_play_time.csv"):
        map_name = file.split("_play_time.csv")[0]
        play_time = 0
        with open(f"{dir}/{file}", "r") as f:
            for line in f.readlines():
                time = float(line)
                total_play_time += time
                play_time += time
        logs.append(f"{map_name} play time: {play_time / 60 / 60:.2f} hours")
    elif file.endswith("_run_times.csv"):
        map_name = file.split("_run_times.csv")[0]
        best_time = None
        with open(f"{dir}/{file}", "r") as f:
            for line in f.readlines():
                time = float(line)
                if best_time is None or time < best_time:
                    best_time = time
        logs.append(f"{map_name} best time: {best_time:.2f} seconds")

logs.sort()
print("\n".join(logs))
print()
print(f"Total play time: {total_play_time / 60 / 60:.2f} hours")
