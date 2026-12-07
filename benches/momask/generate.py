"""Generate joint-position clips with MoMask and convert them with its own IK.

Run with the Python environment of a MoMask checkout (with its pretrained
checkpoints downloaded, as its README describes):

    python generate.py PATH/TO/momask-codes --out data

The checkout is only read. For every prompt and seed, this writes to the
output folder:

- joints/<clip>.npy: the generated joint positions, [frames, 22, 3], meters,
  Y up, 20 fps, as MoMask's ``recover_from_ric`` returns them;
- momask/<clip>_it<N>.bvh: the same clip converted by MoMask's
  ``Joint2BVHConvertor`` (the converter its ``gen_t2m.py`` uses) with N = 10
  and 100 iterations of its IK, foot IK off;
- momask/<clip>_it<N>_glb.npy: the joint positions MoMask's converter
  reconstructs, used to check the BVH reader of evaluate.py;
- clips.json: prompt, seed, length and MoMask's conversion time per clip.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

PROMPTS = [
    "a person walks forward slowly.",
    "a person runs forward quickly.",
    "a person jumps up and down in place.",
    "a person waves with the right hand.",
    "a person sits down on a chair and then stands up.",
    "a person kicks with the left leg.",
    "a person throws a punch with the right arm and then a left hook.",
    "a person does a cartwheel.",
    "a person dances happily, swinging both arms.",
    "a person walks in a circle counterclockwise.",
    "a person crouches down and picks something up from the floor.",
    "a person climbs up a set of stairs.",
    "a person stretches both arms over the head.",
    "a person jogs in place.",
    "a person bows politely.",
    "a person walks backwards carefully.",
    "a person hops on the right foot.",
    "a person turns around and walks back.",
    "a person claps hands above the head.",
    "a person does a squat three times.",
    "a person lunges forward with the right leg.",
    "a person plays the guitar while standing.",
    "a person swims the breaststroke in the air.",
    "a person staggers like they are drunk.",
    "a person sneaks forward on tiptoes.",
    "a person throws a ball overhand.",
    "a person shoots a basketball.",
    "a person swings a golf club.",
    "a person crawls on hands and knees.",
    "a person lies down on the ground and gets up.",
    "a person balances on one leg with arms out.",
    "a person does jumping jacks.",
    "a person salutes with the right hand.",
    "a person looks around nervously while standing.",
    "a person walks like a zombie with arms forward.",
    "a person spins around twice.",
    "a person does a side step to the left then to the right.",
    "a person stumbles and catches their balance.",
    "a person lifts a heavy box and carries it forward.",
    "a person practices kung fu moves.",
]
LENGTHS = [40, 60, 80, 100, 120, 140, 160, 196]  # frames at 20 fps, multiples of 4
SEEDS = [10107, 2026]
ITERATIONS = [10, 100]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("momask", type=Path, help="path to a momask-codes checkout")
    parser.add_argument("--out", type=Path, default=Path("data"), help="output folder")
    args = parser.parse_args()
    out = args.out.resolve()
    momask = args.momask.resolve()

    # MoMask's scripts expect to run from the checkout, with their options
    # parsed from the command line.
    os.chdir(momask)
    sys.path.insert(0, str(momask))
    sys.argv = ["gen", "--gpu_id", "0"]

    import gen_t2m as g
    import numpy as np
    import torch
    from options.eval_option import EvalT2MOptions
    from utils.fixseed import fixseed
    from utils.get_opt import get_opt
    from utils.motion_process import recover_from_ric
    from visualization.joints2bvh import Joint2BVHConvertor

    opt = EvalT2MOptions().parse()
    opt.device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    root = Path(opt.checkpoints_dir) / opt.dataset_name
    model_opt = get_opt(str(root / opt.name / "opt.txt"), device=opt.device)
    vq_opt = get_opt(str(root / model_opt.vq_name / "opt.txt"), device=opt.device)
    vq_opt.dim_pose = 263
    vq_model, vq_opt = g.load_vq_model(vq_opt)
    model_opt.num_tokens = vq_opt.nb_code
    model_opt.num_quantizers = vq_opt.num_quantizers
    model_opt.code_dim = vq_opt.code_dim
    res_opt = get_opt(str(root / opt.res_name / "opt.txt"), device=opt.device)
    res_model = g.load_res_model(res_opt, vq_opt, opt)
    t2m = g.load_trans_model(model_opt, opt, "latest.tar")
    for model in (t2m, vq_model, res_model):
        model.eval()
        model.to(opt.device)
    mean = np.load(root / model_opt.vq_name / "meta" / "mean.npy")
    std = np.load(root / model_opt.vq_name / "meta" / "std.npy")

    (out / "joints").mkdir(parents=True, exist_ok=True)
    (out / "momask").mkdir(parents=True, exist_ok=True)
    lengths = [LENGTHS[i % len(LENGTHS)] for i in range(len(PROMPTS))]
    converter = Joint2BVHConvertor()
    clips = []
    for s, seed in enumerate(SEEDS):
        fixseed(seed)
        token_lengths = torch.LongTensor(lengths).to(opt.device) // 4
        with torch.no_grad():
            ids = t2m.generate(
                PROMPTS,
                token_lengths,
                timesteps=opt.time_steps,
                cond_scale=opt.cond_scale,
                temperature=opt.temperature,
                topk_filter_thres=opt.topkr,
                gsample=opt.gumbel_sample,
            )
            ids = res_model.generate(ids, PROMPTS, token_lengths, temperature=1, cond_scale=5)
            motions = vq_model.forward_decoder(ids).detach().cpu().numpy() * std + mean

        for k, (prompt, frames) in enumerate(zip(PROMPTS, lengths, strict=True)):
            name = f"clip_{s}_{k:02d}"
            features = torch.from_numpy(motions[k][:frames]).float()
            joints = recover_from_ric(features, 22).numpy()
            np.save(out / "joints" / f"{name}.npy", joints.astype(np.float32))
            row = {"name": name, "prompt": prompt, "frames": frames, "seed": seed}
            for iterations in ITERATIONS:
                bvh = out / "momask" / f"{name}_it{iterations}.bvh"
                start = time.perf_counter()
                _, positions = converter.convert(
                    joints, filename=str(bvh), iterations=iterations, foot_ik=False
                )
                row[f"momask_it{iterations}_seconds"] = time.perf_counter() - start
                np.save(
                    out / "momask" / f"{name}_it{iterations}_glb.npy",
                    positions.astype(np.float32),
                )
            clips.append(row)
            print(f"{name} {frames:3d} frames  {prompt}", flush=True)

    (out / "clips.json").write_text(json.dumps(clips, indent=1), encoding="utf-8")
    print(f"wrote {len(clips)} clips to {out}")


if __name__ == "__main__":
    main()
