"""Train the PPO agent:  ros2 run city_car train_rl --steps 200000"""
import argparse
import os

import numpy as np
import torch
from stable_baselines3 import PPO

from city_car.rl_env import LaneEnv


def score(model, episodes=20):
    env, errors, speeds, crashes, rewards = LaneEnv(), [], [], 0, 0.0
    for seed in range(episodes):
        obs, _ = env.reset(seed=10_000 + seed)
        off = ended = False
        while not (off or ended):
            obs, reward, off, ended, info = env.step(model.predict(obs, deterministic=True)[0])
            errors.append(info['error'])
            speeds.append(info['speed'])
            rewards += reward
        crashes += off
    return (f'reward {rewards / episodes:7.1f}   left the lane {crashes}/{episodes}   '
            f'lane error {np.mean(errors):.2f} m   speed {np.mean(speeds):.1f} m/s')


def main():
    args = argparse.ArgumentParser()
    args.add_argument('--steps', type=int, default=200_000)
    args.add_argument('--out', default=os.path.expanduser('~/city_car_sim/models/ppo_lane.zip'))
    args = args.parse_args()
    torch.set_num_threads(1)        # faster than many threads for such a small network
    model = PPO('MlpPolicy', LaneEnv(), n_steps=2048, batch_size=128, gamma=0.98, learning_rate=5e-4,
                policy_kwargs={'net_arch': [64, 64], 'log_std_init': -0.7}, device='cpu', seed=1, verbose=0)
    print('before training:', score(model), flush=True)
    for part in range(4):
        model.learn(args.steps // 4, reset_num_timesteps=part == 0)
        print(f'{(part + 1) * 25:3d}% trained:  ', score(model), flush=True)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    model.save(args.out)
    print('saved', args.out)


if __name__ == '__main__':
    main()
