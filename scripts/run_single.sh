#!/bin/bash

SEED=""
INPUT_FILE=""
SIZE=""
OUTPUT_FOLDER=""
ALGORITHM=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    -s|--seed)
      SEED="$2"
      shift 2
      ;;
    -i|--input)
      INPUT_FILE="$2"
      shift 2
      ;;
    -z|--size)
      SIZE="$2"
      shift 2
      ;;
    -o|--output)
      OUTPUT_FOLDER="$2"
      shift 2
      ;;
    -a|--algorithm)
      ALGORITHM="$2"
      shift 2
      ;;
    *)
      echo "Invalid argument: $1"
      echo "Usage: ./scripts/run_single.sh --seed <value> --input <path instance> --size <number> --output <path output folder> --algorithm <algorithm name>"
      exit 1
      ;;
  esac
done


# Map size to max time
max_time=300 # default value is 300 seconds
if [ "$SIZE" == "100" ]; then
  max_time=300
elif [ "$SIZE" == "200" ]; then
  max_time=900
elif [ "$SIZE" == "400" ]; then
  max_time=900
elif [ "$SIZE" == "600" ]; then
  max_time=1800
elif [ "$SIZE" == "800" ]; then
  max_time=3600
elif [ "$SIZE" == "1000" ]; then
  max_time=3600
else
  echo "Invalid size: $SIZE"
  exit 1
fi

echo "Max time: $max_time"
echo "Seed: $SEED"
echo "Input file: $INPUT_FILE"
echo "Size: $SIZE"
echo "Output: $OUTPUT_FOLDER"
echo "Algorithm: $ALGORITHM"
# Check required parameters
if [[ -z "$SEED" || -z "$INPUT_FILE" || -z "$SIZE" || -z "$OUTPUT_FOLDER" || -z "$ALGORITHM" ]]; then
  echo "Missing required parameters!"
  echo "Correct usage:"
  echo "  ./scripts/run_single.sh --seed 20521888 --input lc101.txt --size 100 --output ./outputs/BP/lr101 --algorithm BP"
  exit 1
fi

mkdir -p ./compiled
# --- Compile the code ---
if [ "$ALGORITHM" == "BP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/BP.cpp -o ./compiled/BP
elif [ "$ALGORITHM" == "OP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/OP.cpp -o ./compiled/OP
elif [ "$ALGORITHM" == "ACO_BP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/ACO_BP.cpp -o ./compiled/ACO_BP
elif [ "$ALGORITHM" == "ACO_OP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/ACO_OP.cpp -o ./compiled/ACO_OP
elif [ "$ALGORITHM" == "ECACO_OP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/ECACO_OP.cpp -o ./compiled/ECACO_OP
elif [ "$ALGORITHM" == "ECACO_BP" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/ECACO_BP.cpp -o ./compiled/ECACO_BP
elif [ "$ALGORITHM" == "MS_ALNS" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/MS_ALNS.cpp -o ./compiled/MS_ALNS
elif [ "$ALGORITHM" == "AHNS" ]; then
  g++ -pthread -Wall -O3 -std=c++11 -DIL_STD -Wno-ignored-attributes ./code/AHNS.cpp -o ./compiled/AHNS
else
  echo "Invalid algorithm: $ALGORITHM"
  exit 1
fi

# create output folder if not exists
mkdir -p "$OUTPUT_FOLDER"

output="$OUTPUT_FOLDER/out.txt" # log terminal
log_score="$OUTPUT_FOLDER/log_score.txt" # log score
log_sol="$OUTPUT_FOLDER/log_sol.txt" # log solution

# --- Run the code ---
./compiled/$ALGORITHM "$INPUT_FILE" "$log_score" "$log_sol" "$max_time" "$SEED" > "$output" 
