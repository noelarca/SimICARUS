import numpy as np
from scipy.io import savemat, loadmat

def extract_blocks(lines):
    blocks = []
    current_block = []
    i = 0
    while i < len(lines):
        line = lines[i]
        if line == "***************************************************************************************************************************************************************************************** \n" or i == len(lines) - 1:
            blocks.append(current_block)
            current_block = []
        else:
            current_block.append(line)
        i += 1
    del blocks[0]  # Remove the first empty block
    return blocks

def process_block(blocks):
    data = {}
    for block in blocks:
        alpha = block[9].split()[1]
        beta = block[10].split()[1]
        print(f"alpha: {alpha}, beta: {beta}")  # Debug
        dCmx = [float(x) for x in block[41].split()[2:5]]
        print(f"dCmx: {dCmx}")  # Debug
        dCmy = [float(x) for x in block[42].split()[2:5]]
        print(f"dCmy: {dCmy}")  # Debug
        dCmz = [float(x) for x in block[43].split()[2:5]]
        print(f"dCmz: {dCmz}")  # Debug
        dCmxCG1 = [float(x) for x in block[41].split()[9:11]]
        print(f"dCmxCG1: {dCmxCG1}")  # Debug
        print(f"Block 41: {block[41]}")  # Debug
        print(len(block[41]))  # Debug
    return data

f = open(".test\\Modello_APA_v6.stab", "r")



lines = f.readlines()
blocks = extract_blocks(lines)
data = process_block(blocks)

print (len(blocks))  # Debug


