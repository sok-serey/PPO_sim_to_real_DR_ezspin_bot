"""Export trained command-velocity policy to ONNX and pure C header (actor.h).

Usage:
    python cmd_mission/export_cmd.py <model.zip> [output.h]
"""

from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO


class OnnxActor(torch.nn.Module):
    """Wraps SB3 PPO Actor policy into a clean inference module for ONNX."""

    def __init__(self, policy):
        super().__init__()
        self.policy = policy

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        features = self.policy.extract_features(obs)
        latent_pi, _ = self.policy.mlp_extractor(features)
        mean_actions = self.policy.action_net(latent_pi)
        return torch.clamp(mean_actions, -1.0, 1.0)


def export_sb3_to_onnx(model_path: str | Path, output_path: str | Path | None = None) -> Path:
    """Exports SB3 policy to ONNX format."""
    model_path = Path(model_path)
    output_path = Path(output_path) if output_path else model_path.with_suffix(".onnx")

    print(f"Loading policy from {model_path}...")
    model = PPO.load(str(model_path), device="cpu")
    obs_dim = model.observation_space.shape[0]

    actor = OnnxActor(model.policy)
    actor.eval()

    dummy_input = torch.zeros((1, obs_dim), dtype=torch.float32)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    torch.onnx.export(
        actor,
        dummy_input,
        str(output_path),
        export_params=True,
        opset_version=14,
        do_constant_folding=False,
        input_names=["observation"],
        output_names=["action"],
        dynamic_axes={"observation": {0: "batch"}, "action": {0: "batch"}},
        dynamo=False,
    )
    print(f"Exported ONNX model to: {output_path}")
    return output_path


def _array_to_c(arr: np.ndarray, name: str) -> str:
    flat = arr.flatten().astype(np.float32)
    shape = " x ".join(str(s) for s in arr.shape)
    formatted_vals = []
    chunk_size = 8
    for i in range(0, len(flat), chunk_size):
        chunk = flat[i : i + chunk_size]
        formatted_vals.append("    " + ", ".join(f"{v:.8f}f" for v in chunk))
    values_str = ",\n".join(formatted_vals)
    return f"// Shape: {shape}\nstatic const float {name}[{len(flat)}] = {{\n{values_str}\n}};\n"


def export_sb3_to_c(model_path: str | Path, output_path: str | Path | None = None) -> Path:
    """Extracts weights directly from SB3 PyTorch model into pure C99/C++ actor.h."""
    model_path = Path(model_path)
    output_path = Path(output_path) if output_path else model_path.with_suffix(".h")

    model = PPO.load(str(model_path), device="cpu")
    policy = model.policy

    # Extract sequential layers
    layers = []
    # Layer 0
    w0 = policy.mlp_extractor.policy_net[0].weight.detach().cpu().numpy()
    b0 = policy.mlp_extractor.policy_net[0].bias.detach().cpu().numpy()
    layers.append((w0, b0))

    # Layer 1
    w1 = policy.mlp_extractor.policy_net[2].weight.detach().cpu().numpy()
    b1 = policy.mlp_extractor.policy_net[2].bias.detach().cpu().numpy()
    layers.append((w1, b1))

    # Output Layer
    w2 = policy.action_net.weight.detach().cpu().numpy()
    b2 = policy.action_net.bias.detach().cpu().numpy()
    layers.append((w2, b2))

    obs_size = layers[0][0].shape[1]
    action_size = layers[-1][1].shape[0]
    num_layers = len(layers)

    header = []
    header.append("// DO NOT EDIT: Auto-generated actor policy for microcontroller deployment")
    header.append(f"// Source: {model_path.name}")
    header.append("// Pure C99 & C++ compatible (ESP32, Teensy, STM32, Arduino)")
    header.append("")
    header.append("#ifndef ACTOR_POLICY_H")
    header.append("#define ACTOR_POLICY_H")
    header.append("")
    header.append("#include <math.h>  // for tanhf()")
    header.append("")
    header.append("#ifdef __cplusplus")
    header.append('extern "C" {')
    header.append("#endif")
    header.append("")
    header.append(f"#define ACTOR_OBS_SIZE    {obs_size}")
    header.append(f"#define ACTOR_ACTION_SIZE {action_size}")
    header.append(f"#define ACTOR_NUM_LAYERS  {num_layers}")
    header.append("")

    for i, (w, b) in enumerate(layers):
        header.append(_array_to_c(w, f"layer{i}_weight"))
        header.append(_array_to_c(b, f"layer{i}_bias"))

    # Activation inference function
    header.append("/**")
    header.append(" * Run forward inference on microcontroller.")
    header.append(" * @param obs    Input observation array (size: ACTOR_OBS_SIZE)")
    header.append(" * @param action Output action array (size: ACTOR_ACTION_SIZE), in range [-1.0, 1.0]")
    header.append(" */")
    header.append("static inline void actor_forward(const float *obs, float *action) {")

    layer_sizes = [layers[0][0].shape[1]] + [l[1].shape[0] for l in layers]
    max_hidden = max(layer_sizes[1:-1]) if len(layer_sizes) > 2 else layer_sizes[1]

    header.append(f"    float buf0[{max_hidden}];")
    header.append(f"    float buf1[{max_hidden}];")
    header.append("    const float *cur_in = obs;")
    header.append("    float *cur_out = buf0;")
    header.append("")

    for i in range(num_layers):
        in_dim = layers[i][0].shape[1]
        out_dim = layers[i][0].shape[0]
        is_last = (i == num_layers - 1)

        header.append(f"    // Layer {i}: {in_dim} -> {out_dim}")
        if is_last:
            header.append("    cur_out = action;")
        else:
            header.append(f"    cur_out = (i % 2 == 0) ? buf0 : buf1;" if i > 1 else f"    cur_out = buf{i % 2};")

        header.append(f"    for (int o = 0; o < {out_dim}; o++) {{")
        header.append(f"        float sum = layer{i}_bias[o];")
        header.append(f"        const float *w_row = &layer{i}_weight[o * {in_dim}];")
        header.append(f"        for (int j = 0; j < {in_dim}; j++) {{")
        header.append(f"            sum += cur_in[j] * w_row[j];")
        header.append("        }")
        if not is_last:
            header.append("        cur_out[o] = tanhf(sum);  // Tanh activation")
        else:
            header.append("        // Output layer: clamp to [-1, 1]")
            header.append("        if (sum > 1.0f) sum = 1.0f;")
            header.append("        else if (sum < -1.0f) sum = -1.0f;")
            header.append("        cur_out[o] = sum;")
        header.append("    }")
        if not is_last:
            header.append("    cur_in = cur_out;")
            header.append("")

    header.append("}")
    header.append("")
    header.append("#ifdef __cplusplus")
    header.append("}")
    header.append("#endif")
    header.append("")
    header.append("#endif // ACTOR_POLICY_H")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(header) + "\n")

    print(f"Generated standalone C header: {output_path}")
    return output_path


def main():
    parser = argparse.ArgumentParser(description="Export SB3 model to ONNX and actor.h")
    parser.add_argument("model", help="Path to model .zip")
    parser.add_argument("-o", "--output", default=None, help="Output .h path")
    args = parser.parse_args()

    model_p = Path(args.model)
    onnx_p = model_p.with_suffix(".onnx")
    h_p = Path(args.output) if args.output else model_p.with_suffix(".h")

    export_sb3_to_onnx(model_p, onnx_p)
    export_sb3_to_c(model_p, h_p)


if __name__ == "__main__":
    main()
