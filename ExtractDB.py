import numpy as np
from scipy.io import savemat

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

def reorder_data(data):
    alphas = sorted({key[0] for key in data})
    betas = sorted({key[1] for key in data})
    rhos = sorted({key[2] for key in data})
    machs = sorted({key[3] for key in data})

    condition_shape = (len(rhos), len(machs), len(alphas), len(betas))
    dCm = np.full(condition_shape + (3, 2), np.nan)
    dCmCG1_3 = np.full(condition_shape + (3, 3), np.nan)
    rho_indices = {value: index for index, value in enumerate(rhos)}
    mach_indices = {value: index for index, value in enumerate(machs)}
    alpha_indices = {value: index for index, value in enumerate(alphas)}
    beta_indices = {value: index for index, value in enumerate(betas)}

    for (alpha, beta, rho, mach), record in data.items():
        index = (
            rho_indices[rho],
            mach_indices[mach],
            alpha_indices[alpha],
            beta_indices[beta],
        )
        dCm[index] = record["dCm"]
        dCmCG1_3[index] = record["dCmCG1_3"]

    return {
        "rhos": np.asarray(rhos),
        "machs": np.asarray(machs),
        "alphas": np.asarray(alphas),
        "betas": np.asarray(betas),
        "dCm": dCm,
        "dCmCG1_3": dCmCG1_3,
    }

def process_block(blocks):
    data = {}
    for block in blocks:
        mach = float(block[8].split()[1])
        alpha = float(block[9].split()[1])
        beta = float(block[10].split()[1])
        rho = float(block[11].split()[1])

        # Estrazione delle derivate dei coefficienti di momento aerodinamico
        # dCmx, dCmy, dCmz sono le derivate dei coefficienti di momento aerodinamico
        # dCmxCG1_3, dCmyCG1_3, dCmzCG1_3 sono le derivate dei coefficienti di momento aerodinamico con le control surfaces
        dCmx = [float(x) for x in block[41].split()[2:4]]
        dCmxCG1_3 = [float(x) for x in block[41].split()[9:12]]
        dCmy = [float(x) for x in block[42].split()[2:4]]
        dCmyCG1_3 = [float(x) for x in block[42].split()[9:12]]
        dCmz = [float(x) for x in block[43].split()[2:4]]
        dCmzCG1_3 = [float(x) for x in block[43].split()[9:12]]
        dCm = np.array([dCmx, dCmy, dCmz])
        dCmCG1_3 = np.array([dCmxCG1_3, dCmyCG1_3, dCmzCG1_3])

        # Estrazione delle derivate e dei valori dei coefficienti di forza aerodinamica
        # dCla, dCda sono le derivate dei coefficienti di forza aerodinamica rispetto all'angolo di attacco e al deflusso
        Cl = float(block[44].split()[1])                    # Io per sicurezza uno spazio lo metto per i coefficienti
        Cd = float(block[45].split()[1])                    # non so se servano. Evantualmente posso estrarli anche dal file .polar
        dCla = float(block[44].split()[2])                  # Servono anche quelli provenienti dai control groups?
        dCda = float(block[45].split()[2])

        key = (alpha, beta, rho, mach)
        if key in data:
            raise ValueError(f"Duplicate data block for conditions {key}")
        data[key] = {
            "dCm": dCm,
            "dCmCG1_3": dCmCG1_3,
            "Cl": Cl,
            "Cd": Cd,
            "dCla": dCla,
            "dCda": dCda
        }

    return data


def main():
    fin= ".test\\Modello_APA_v6.stab"
    fout = ".test\\Modello_APA_v6.mat"
    with open(fin, "r", encoding="utf-8") as f:
        lines = f.readlines()
    blocks = extract_blocks(lines)
    records = process_block(blocks)
    data = reorder_data(records)
    savemat(fout, {"data": data})

if __name__ == "__main__":
    main()