
cd ../../

# Define the build folder name
BUILD_DIR="build"

# Check if the build directory exists
if [ -d "$BUILD_DIR" ]; then
    echo "Build directory '$BUILD_DIR' already exists."
else
    echo "Build directory '$BUILD_DIR' not found. Creating it..."
    mkdir "$BUILD_DIR" && echo "Build directory '$BUILD_DIR' created successfully."
fi

cd $BUILD_DIR
cmake ..
make 
make install
