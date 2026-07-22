# Generate an eval_multi.toml with one Learning controller per model epoch
# Usage: python3 gen_eval_multi.py <out_file> <dataset> <num_epochs>
#   e.g. python3 gen_eval_multi.py ${CoverageControl_ws}/d50k/params/eval_multi.toml d50k 100
# Epochs are every STEP up to num_epochs, plus the final epoch (num_epochs - 1).
import sys

STEP = 5
NUM_ENVIRONMENTS = 100
NUM_STEPS = 1200
EVERY_NUM_STEPS = 5
CNN_MAP_SIZE = 32

CVT_NAMES = ["DecentralizedCVT", "ClairvoyantCVT", "CentralizedCVT"]
NAMED_MODELS = [("lpac_train", "model_train"), ("lpac_val", "model_val")]

HEADER = """EvalDir = "${{CoverageControl_ws}}/{ds}/eval/" # Absolute location
EnvironmentConfig = "${{CoverageControl_ws}}/{ds}/params/coverage_control_params.toml" # Absolute location

EnvironmentDataDir = "${{CoverageControl_ws}}/{ds}/envs/" # Absolute location
NumEnvironments = {num_environments}
NumSteps = {num_steps}
EveryNumSteps = {every_num_steps}

"""

CVT_CONTROLLER = """
[[Controllers]]
Name = "{name}"{comment}
Algorithm = "{name}"
Type = "CVT"
"""

LEARNING_CONTROLLER = """
[[Controllers]]
Name = "{name}"
Type = "Learning"
ModelStateDict = "${{CoverageControl_ws}}/{ds}/models/{model}.pt"
LearningParams = "${{CoverageControl_ws}}/{ds}/params/learning_params.toml"
UseCommMap = true
UseCNN = true
CNNMapSize = {cnn_map_size}
"""


def generate(ds, num_epochs):
    out = [HEADER.format(ds=ds,
                         num_environments=NUM_ENVIRONMENTS,
                         num_steps=NUM_STEPS,
                         every_num_steps=EVERY_NUM_STEPS)]

    for i, name in enumerate(CVT_NAMES):
        comment = " # Creates a subdirectory with this name" if i == 0 else ""
        out.append(CVT_CONTROLLER.format(name=name, comment=comment))

    epochs = list(range(0, num_epochs, STEP))
    if epochs[-1] != num_epochs - 1:  # always include the final epoch
        epochs.append(num_epochs - 1)
    models = NAMED_MODELS + [(f"lpac{e}", f"model_epoch{e}") for e in epochs]

    for name, model in models:
        out.append(LEARNING_CONTROLLER.format(name=name, model=model, ds=ds,
                                              cnn_map_size=CNN_MAP_SIZE))

    return "".join(out)


if len(sys.argv) != 4:
    sys.exit(f"Usage: {sys.argv[0]} <out_file> <dataset> <num_epochs>")

out_file = sys.argv[1]
dataset = sys.argv[2]
num_epochs = int(sys.argv[3])

if num_epochs < 1:
    sys.exit("num_epochs must be positive")

with open(out_file, "w") as f:
    f.write(generate(dataset, num_epochs))
print(f"Wrote {out_file}")
