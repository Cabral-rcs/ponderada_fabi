from setuptools import setup

package_name = 'cg_solver'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rafael Cabral da Silva',
    maintainer_email='rafael.silva2@sou.inteli.edu.br',
    description='Navegação e mapeamento do labirinto do Culling Games',
    license='MIT',
    entry_points={
        'console_scripts': [
            'navegar = cg_solver.navegar:main',
            'mapear = cg_solver.mapear:main',
        ],
    },
)
