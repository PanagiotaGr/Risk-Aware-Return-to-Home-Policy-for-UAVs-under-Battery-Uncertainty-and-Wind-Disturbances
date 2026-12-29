"""Train the Q table that the RL agent node flies with."""

import argparse

import numpy as np

from uav_reinflearning.q_policy import save, train


def main(args=None) -> None:
    """Parse the options, train and save."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes', type=int, default=400000)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--output', default='q_table.json')
    options = parser.parse_args(args)
    table, rewards, bins, flight = train(options.episodes, options.seed)
    save(options.output, table, rewards, bins, flight, options.seed)
    print(f'Saved {options.output}; mean reward of the last 5 %: '
          f'{np.mean(rewards[-options.episodes // 20:]):.2f}')


if __name__ == '__main__':
    main()
