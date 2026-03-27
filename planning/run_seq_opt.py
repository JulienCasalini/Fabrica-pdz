import os
os.environ['OMP_NUM_THREADS'] = '1'
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
import networkx as nx
import pickle
import matplotlib.pyplot as plt
from time import time
import json
from tqdm import tqdm
from argparse import ArgumentParser
from functools import total_ordering
from scipy.spatial.transform import Rotation as R
import random


class GraspScore:
    def __init__(self, scores, maximize):
        self.scores = scores
        self.maximize = maximize
    def __lt__(self, other):
        for score, other_score, maximize in zip(self.scores, other.scores, self.maximize):
            if score < other_score: return maximize
            elif score > other_score: return not maximize
        return False
    def __gt__(self, other):
        for score, other_score, maximize in zip(self.scores, other.scores, self.maximize):
            if score > other_score: return maximize
            elif score < other_score: return not maximize
        return False
    def __iter__(self): return iter(self.scores)
    def __getitem__(self, index): return self.scores[index]
    def __setitem__(self, index, value): self.scores[index] = value
    def copy(self): return GraspScore(self.scores.copy(), self.maximize.copy())

class SequenceOptimizer:
    def __init__(self, G_preced, grasps):
        self.G_preced = G_preced
        self.grasps = grasps['grasps']
        self.parts = list(self.grasps.keys())
        for part in self.parts: 
            if 'move' in self.grasps[part]:
                # if it's already a dict, we skip
                if isinstance(self.grasps[part]['move'], list):
                    temp_dict = {}
                    for g in self.grasps[part]['move']:
                        if isinstance(g, list) or isinstance(g, tuple):
                            temp_dict[g[0].grasp_id] = g
                        else:
                            temp_dict[g.grasp_id] = [g] # wrap in list just in case
                    self.grasps[part]['move'] = temp_dict
                else:
                    # it might be a dict already but values might not be wrapped
                    # Ensure everything is a list wrapped correctly
                    temp_dict = {}
                    for k, g in self.grasps[part]['move'].items():
                        if isinstance(g, list) or isinstance(g, tuple):
                            temp_dict[k] = g
                        else:
                            temp_dict[k] = [g]
                    self.grasps[part]['move'] = temp_dict

        self.gripper = grasps['gripper']
        self.arm = grasps['arm']
        if 'settings' in grasps:
            self.offset_delta = grasps['settings'].get('offset_delta', 0)
        else:
            self.offset_delta = 0

    def _find_root_node(self, tree):
        for node in tree.nodes:
            if tree.in_degree(node) == 0: return node
        raise ValueError(f'[run_seq_opt] Root node not found')

    def _check_grasp_move_valid(self, grasp_move_id, parts_remain, part_move):
        grasp = self.grasps[part_move]['move'][grasp_move_id]
        if isinstance(grasp, list) or isinstance(grasp, tuple):
            grasp_move = grasp[0]
        else:
            grasp_move = grasp
            
        parts_in_collision_move = grasp_move.parts_in_collision_move
        return set(parts_remain).intersection(parts_in_collision_move) == set()
        
    def _convert_part_tree_to_grasp_tree(self, part_tree, verbose=False):
        grasp_tree = nx.DiGraph() 
        part_root_node = self._find_root_node(part_tree)
        parent_nodes = {part_root_node}
        num_layers = len(self.parts) - 1
        grasp_tree.add_node((part_root_node[0], None, None))
        
        for i in tqdm(range(num_layers), desc='tree conversion', disable=not verbose):
            child_nodes = set()
            for parent_node in parent_nodes:
                if not part_tree.nodes[parent_node]['feasible']: continue
                for child_node in part_tree.successors(parent_node):
                    if not part_tree.nodes[child_node]['feasible']: continue
                    child_edge_info = part_tree.edges[parent_node, child_node]
                    if not child_edge_info['feasible']: continue
                    child_part = child_edge_info['part']
                    child_grasp_ids = child_edge_info['grasp_ids']
                    child_nodes.add(child_node)
                    parts_remain = list(child_node[0])
                    for child_grasp_id in child_grasp_ids:
                        if not self._check_grasp_move_valid(child_grasp_id, parts_remain, child_part): continue
                        if i == 0:
                            grasp_tree.add_edge((parent_node[0], None, None), (child_node[0], child_part, child_grasp_id))
                        else:
                            for g_node in list(grasp_tree.nodes):
                                if g_node[0] == parent_node[0]:
                                    grasp_tree.add_edge(g_node, (child_node[0], child_part, child_grasp_id))
            parent_nodes = child_nodes
            if len(parent_nodes) == 0: return None
        return grasp_tree

    def _get_move_grasp_score(self, grasp_move):
        path = self.G_preced.nodes[grasp_move.part_id]['path']
        assert path is not None
        direction = path[0][:3] - path[1][:3]
        if np.linalg.norm(direction) > 1e-6: direction /= np.linalg.norm(direction)
        else: direction = np.array([0,0,1.])
        
        contact_points = []
        for pair in grasp_move.contact_points: contact_points.extend(pair)
        if len(contact_points) == 0: return np.inf
        contact_points = np.array(contact_points)
        finger_center = np.mean(contact_points, axis=0)

        COM = self.G_preced.nodes[grasp_move.part_id]["com"]
        net_torque = np.cross(COM - finger_center, direction)
        return np.linalg.norm(net_torque) / len(contact_points)
        
    def _get_all_move_grasp_scores(self):
        grasp_scores = {}
        for part in self.parts:
            grasp_scores[part] = {}
            if self.G_preced.nodes[part]['path'] is None:
                for grasp_id, grasp in self.grasps[part]['move'].items():
                    grasp_scores[part][grasp_id] = 0.0
                continue 
            for grasp_id, grasp in self.grasps[part]['move'].items():
                if isinstance(grasp, list) or isinstance(grasp, tuple):
                    g = grasp[0]
                else: g = grasp
                grasp_scores[part][grasp_id] = self._get_move_grasp_score(g)
        return grasp_scores

    def optimize(self, grasp_tree, verbose=False):
        num_layers = len(self.parts) - 1
        root_node = self._find_root_node(grasp_tree)
        maximize = [False]
        root_grasp_score = GraspScore([0], maximize)
        worst_grasp_score = GraspScore([np.inf], maximize)

        DP = [{} for _ in range(num_layers + 1)] 
        prev = [{} for _ in range(num_layers + 1)]

        DP[0] = {root_node: root_grasp_score}
        prev[0] = {root_node: None}
        parent_nodes = [root_node]
        
        move_grasp_scores = self._get_all_move_grasp_scores()

        for layer in tqdm(range(1, num_layers + 1), desc='dynamic programming', disable=not verbose):
            for parent_node in parent_nodes: 
                for child_node in grasp_tree.successors(parent_node):
                    if child_node not in DP[layer]:
                        DP[layer][child_node] = worst_grasp_score.copy()
                        prev[layer][child_node] = None

                    _, move_part, move_grasp_id = child_node
                    move_score = move_grasp_scores[move_part][move_grasp_id]
                    
                    sum_move_score = DP[layer - 1][parent_node][0] + move_score
                    new_score = GraspScore([sum_move_score], maximize)

                    if new_score > DP[layer][child_node]:
                        DP[layer][child_node] = new_score
                        prev[layer][child_node] = parent_node
                        
            parent_nodes = list(DP[layer].keys())
            
        optimal_leaf_node = None
        optimal_score = worst_grasp_score.copy()
        
        for leaf_node, score in DP[-1].items():
            if score > optimal_score:
                optimal_score = score
                optimal_leaf_node = leaf_node
                
        if optimal_leaf_node is None: return None
            
        optimal_path = []
        curr_node = optimal_leaf_node
        for layer in range(num_layers, 0, -1):
            optimal_path.append(curr_node)
            curr_node = prev[layer][curr_node]
            
        print("\noptimal_path length:", len(optimal_path), "num_layers:", num_layers, "path:", optimal_path); optimal_path = optimal_path[::-1]
        
        # build a chain tree
        opt_tree = nx.DiGraph()
        root_parts = tuple(sorted(list(self.parts)))
        curr_tree_node = (root_parts, 'move', None)
        opt_tree.add_node(curr_tree_node, feasible=True)
        
        for i in range(num_layers):
            next_state, move_part, move_grasp_id = optimal_path[i]
            next_tree_node = (next_state, 'move', move_part)
            opt_tree.add_node(next_tree_node, feasible=True)
            opt_tree.add_edge(curr_tree_node, next_tree_node, move_part=move_part, move_grasp_id=move_grasp_id, part=move_part, grasp_ids={move_grasp_id}, feasible=True)
            curr_tree_node = next_tree_node
            
        return opt_tree

    def get_sequence(self, tree):
        root_node = self._find_root_node(tree)
        sequence = []
        grasps_sequence = []
        parent_node = root_node
        while tree.out_degree(parent_node) > 0:
            child_nodes = list(tree.successors(parent_node))
            child_node = child_nodes[0]
            edge_info = tree.edges[parent_node, child_node]
            move_part = edge_info['move_part']
            move_grasp_id = edge_info['move_grasp_id']
            move_grasp = self.grasps[move_part]['move'][move_grasp_id]
            sequence.append(move_part)
            grasps_sequence.append(move_grasp)
            parent_node = child_node
        return sequence, grasps_sequence


def run_seq_opt(log_dir, max_n_seq=None, verbose=False, plot=False):
    t_start = time()
    tree_path = os.path.join(log_dir, 'tree.pkl')
    if not os.path.exists(tree_path):
        print(f'[run_seq_opt] {tree_path} not found')
        return

    with open(tree_path, 'rb') as fp:
        part_tree = pickle.load(fp)

    precedence_path = os.path.join(log_dir, 'precedence.pkl')
    with open(precedence_path, 'rb') as fp:
        G_preced = pickle.load(fp)

    grasps_path = os.path.join(log_dir, 'grasps.pkl')
    with open(grasps_path, 'rb') as fp:
        grasps = pickle.load(fp)

    seq_opt = SequenceOptimizer(G_preced, grasps)
    grasp_tree = seq_opt._convert_part_tree_to_grasp_tree(part_tree, verbose=verbose)
    if grasp_tree is None:
        raise ValueError(f'[run_seq_opt] Failed to convert part tree to grasp tree')

    new_tree = seq_opt.optimize(grasp_tree, verbose=verbose)
    if new_tree is None:
        raise ValueError(f'[run_seq_opt] Failed to find optimal sequence')
        
    with open(os.path.join(log_dir, 'tree_opt.pkl'), 'wb') as f:
        pickle.dump(new_tree, f)

    stats_path = os.path.join(log_dir, 'stats.json')
    if os.path.exists(stats_path):
        with open(stats_path, 'r') as fp:
            stats = json.load(fp)
    else:
        stats = {}
    
    stats['seq_opt'] = {
        'time': round(time() - t_start, 2),
    }

    with open(stats_path, 'w') as fp:
        json.dump(stats, fp, indent=4)
        
    print(f'[run_seq_opt] sequence success: True')

if __name__ == '__main__':
    parser = ArgumentParser()
    parser.add_argument('--log-dir', type=str, required=True)
    parser.add_argument('--max-n-seq', type=int, default=None)
    parser.add_argument('--verbose', action='store_true', default=False)
    parser.add_argument('--plot', action='store_true', default=False)
    args = parser.parse_args()

    run_seq_opt(args.log_dir, max_n_seq=args.max_n_seq, verbose=args.verbose, plot=args.plot)
