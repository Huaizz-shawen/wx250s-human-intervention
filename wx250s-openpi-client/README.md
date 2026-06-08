# OpenPi Evaluation with wx250s

## Minimum steps
1. Setup an openpi policy server at your workstation.
You may refer to [Physical-Intelligence/openpi](https://github.com/Physical-Intelligence/openpi?tab=readme-ov-file#3-spinning-up-a-policy-server-and-running-inference) for instructions on how to set up the openpi policy server.

1. Run evaluation docker image and setup inside the docker
    ```bash
    cd /home/robotiq/projects/wx250s-evaluation/docker && make
    # (now you are in docker container)
    cd /home/robotiq/projects/wx250s-evaluation && ./run_project.sh 
    ```

1. Run evaluation script inside the docker container
    ```bash
    cd /home/robotiq/projects/wx250s-evaluation/docker && make
    # (now you are in docker container)
    cd /home/robotiq/projects/wx250s_openpi_client/openpi-client/src
    python3 main.py \
        --policy_host <WORKSTATION_IP_ADDRESS> \
        --policy_port 8000 \
        --task_prompt "pick up a red flower, and place it in the vase on the left." \
        --control_hz 25.0 \
        --max_steps 5 \
        --policy_action_mode relative_eef
        # Note: you can modify policy_action_mode to "absolute_eef" or "joint_positions" as needed.
    ```

1. To terminate the evaluation, run the following command inside the docker container:

    > [!WARNING]
    > ⚠️ After running the evaluation, you **should HOLD the robot arm manually** before you run `./kill_project.sh` to avoid sudden drop of the robot arm, which may cause damage to the robot or surrounding objects.

    ```bash
    cd /home/robotiq/projects/wx250s-evaluation && ./kill_project.sh
    ```

That is all! Good luck with wx250s evaluation.

---

## Acknowledgements
This codebase was developed during GDPS25 by the VLA research team at FNLP@SII:
- Original developed by Yihai TIAN, Chunbiao FENG, and Jingjing GONG.
- Documenting and maintaining by Yihai TIAN and Pengfang QIAN.
- Special thanks to Li JI, for his careful debugging about rotational representation in EEF control and providing valuable data replay scripts.

This codebase is designed for internal research purpose only.

For more information, please refer to the [documentation](https://fudan-nlp.feishu.cn/wiki/EPgNwng07i33TOkHUH8cZTE9ngh) written by Yihai TIAN.