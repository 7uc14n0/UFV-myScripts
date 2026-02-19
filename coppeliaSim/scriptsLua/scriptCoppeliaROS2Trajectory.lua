-- Script para o robô Pioneer no CoppeliaSim com ROS2
-- Este script implementa a cinemática diferencial do robô e publica sua pose
-- além de receber comandos de velocidade via ROS2. 
-- Requisitos: CoppeliaSim com plugin ROS2 instalado e configurado. 

-- função de callback para receber a pose do robô
function poseCallback(msg)
    sim.addStatusbarMessage(string.format(
        'Pose received: x=%.2f y=%.2f z=%.2f',
        msg.position.x, msg.position.y, msg.position.z
    )) 
end

-- função de callback para receber comandos de velocidade
function cmdVelCallback(msg)
    targetLinearVelocity = msg.linear.x -- velocidade linear desejada
    targetAngularVelocity = msg.angular.z -- velocidade angular desejada
end

-- função de inicialização do script
-- é chamada uma vez quando o script é carregado
function sysCall_init()
    sim = require('sim')            -- funções da API do CoppeliaSim
    simROS2 = require('simROS2')    -- plugin ROS2

    -- Handle do próprio robô
    objectHandle = sim.getObject('.')   -- obtém o handle do objeto atual (o robô)  
    objectAlias = sim.getObjectAlias(objectHandle, 3)   -- obtém o alias do objeto (opcional)

    -- Handles dos motores do Pioneer
    leftMotor = sim.getObjectHandle('Pioneer_p3dx_leftMotor')   -- motor esquerdo
    rightMotor = sim.getObjectHandle('Pioneer_p3dx_rightMotor')  -- motor direito

    -- Inicializa velocidades
    targetLinearVelocity = 0.0 -- velocidade linear desejada
    targetAngularVelocity = 0.0 -- velocidade angular desejada

    -- Publisher para publicar comandos próprios (opcional/teste)
    --publisher = simROS2.createPublisher('/pioneer/cmd_vel', 'geometry_msgs/msg/Twist')

    -- Publisher para pose
    posePublisher = simROS2.createPublisher('/pioneer/pose', 'geometry_msgs/msg/Pose')

    -- Subscriber para comandos de velocidade
    subscriber_cmd = simROS2.createSubscription('/pioneer/cmd_vel', 'geometry_msgs/msg/Twist', 'cmdVelCallback')
end

-- Função sysCall_actuation é chamada a cada passo de simulação
-- é responsável por aplicar as velocidades nos motores do robô
-- é responsável por limpar os recursos alocados, como publishers e subscribers
function sysCall_actuation()
    -- Publica um comando (opcional, para teste em loop interno)
    local twist = {
        linear = { x = 0.1, y = 0.0, z = 0.0 },
        angular = { x = 0.0, y = 0.0, z = 0.2 }
    }
    -- simROS2.publish(publisher, twist)

    -- Cinemática diferencial do Pioneer
    local wheelRadius = 0.0975
    local interWheelDistance = 0.331

    local leftVel = (targetLinearVelocity - targetAngularVelocity * interWheelDistance / 2) / wheelRadius -- velocidade do motor esquerdo
    local rightVel = (targetLinearVelocity + targetAngularVelocity * interWheelDistance / 2) / wheelRadius -- velocidade do motor direito

    sim.setJointTargetVelocity(leftMotor, leftVel)  -- aplica velocidade ao motor esquerdo
    sim.setJointTargetVelocity(rightMotor, rightVel) -- aplica velocidade ao motor direito
end

-- Função sysCall_sensing é chamada a cada passo de simulação
-- é responsável por publicar a pose do robô
-- a pose é composta pela posição e orientação do robô no espaço
function sysCall_sensing()
    local position = sim.getObjectPosition(objectHandle, -1) -- obtém a posição do robô
    local orientation = sim.getObjectQuaternion(objectHandle, -1) -- obtém a orientação do robô

    -- A pose é um objeto com posição e orientação
    local pose = {
        position = {x = position[1], y = position[2], z = position[3]},
        orientation = {
            x = orientation[1],
            y = orientation[2],
            z = orientation[3],
            w = orientation[4]
        }
    }

    simROS2.publish(posePublisher, pose)    -- publica a pose do robô
end

-- Função sysCall_cleanup é chamada quando o script é removido ou a simulação é parada
function sysCall_cleanup()
    simROS2.shutdownPublisher(publisher)
    simROS2.shutdownPublisher(posePublisher)
    simROS2.shutdownSubscription(subscriber_cmd)
end
