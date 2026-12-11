



import json
import os


def get_max_y(json_path):
    # data_root = 'data/stepinfo'
    # step_json = os.path.join(data_root, 'steps_result.json')


    with open(json_path, 'r', encoding='utf-8') as f:
        step_results = json.load(f)

    max_y = float('-inf')

    for id, compartment in step_results.items():
        steps = compartment['steps']

        for step in steps:
            if step['Y2'] > max_y:
                max_y = step['Y2']

    return max_y



if __name__ == '__main__':
    print(get_max_y())
    

